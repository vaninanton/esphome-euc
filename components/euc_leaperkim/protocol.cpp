#include "protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace esphome::euc_leaperkim {

namespace {

constexpr uint8_t HEADER[3] = {0xDC, 0x5A, 0x5C};
constexpr size_t MIN_FRAME_SIZE = 36;   // smallest frame that holds the common payload
constexpr uint8_t CRC_MIN_LEN = 39;     // frames with LEN > 38 end with a CRC
constexpr size_t PAGE_OFFSET = 46;
constexpr uint8_t NOT_SUPPORTED = 0x80;
constexpr uint16_t NOT_SUPPORTED_S16 = 0x8080;

uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] << 8 | p[1]); }
// A signed field divided by its scale; NAN when the wheel marks it as not implemented.
float s16(const uint8_t *p, float scale) {
  const uint16_t raw = u16(p);
  return raw == NOT_SUPPORTED_S16 ? NAN : static_cast<int16_t>(raw) / scale;
}
// Two big-endian words, low word first.
uint32_t u32_word_swapped(const uint8_t *p) { return static_cast<uint32_t>(u16(p + 2)) << 16 | u16(p); }

bool page_of(const uint8_t *frame, size_t len, uint8_t *page) {
  if (len <= PAGE_OFFSET)
    return false;
  *page = frame[PAGE_OFFSET];
  return true;
}

void append_crc(Command *cmd, size_t start) {
  const uint32_t crc = crc32(cmd->data.data() + start, cmd->len - start);
  cmd->data[cmd->len++] = static_cast<uint8_t>(crc >> 24);
  cmd->data[cmd->len++] = static_cast<uint8_t>(crc >> 16);
  cmd->data[cmd->len++] = static_cast<uint8_t>(crc >> 8);
  cmd->data[cmd->len++] = static_cast<uint8_t>(crc);
}

// Appends one frame: magic, total length, CMD, byte 6, `index` padding bytes, the value, CRC.
// `legacy` selects the LkAp magic, where byte 6 is padding instead of a category.
void append_setting(Command *cmd, bool legacy, uint8_t command, uint8_t category, uint8_t index, uint8_t value) {
  const size_t start = cmd->len;
  const uint8_t head[] = {0x4C, static_cast<uint8_t>(legacy ? 0x6B : 0x64), 0x41, 0x70,
                          static_cast<uint8_t>(index + 12), command,
                          static_cast<uint8_t>(legacy ? NOT_SUPPORTED : category)};
  std::memcpy(cmd->data.data() + cmd->len, head, sizeof(head));
  cmd->len += sizeof(head);
  for (uint8_t i = 0; i < index; i++)
    cmd->data[cmd->len++] = NOT_SUPPORTED;
  cmd->data[cmd->len++] = value;
  append_crc(cmd, start);
}

// Charge limit ranges: the wheel limits the voltage itself (147.0-151.6 V on Lynx, 145.8-152.2 V
// on Lynx S, 121.5-126.9 V on Aero and Xeno) and ignores a request far above its range.
constexpr Model MODELS[] = {
    {0, "Sherman", 24, 0, 0, 120},      {1, "Sherman", 24, 0, 0, 120},
    {2, "Abrams", 24, 0, 0, 120},       {3, "Sherman S", 24, 0, 0, 120},
    {4, "Patton", 30, 0, 0, 120},       {5, "Lynx", 36, 145, 20, 66},
    {6, "Sherman L", 36, 145, 0, 120},  {7, "Patton S", 30, 0, 0, 120},
    {8, "Oryx", 42, 0, 0, 120},         {9, "Lynx S", 36, 145, 8, 72},
    {42, "Nosfet Apex", 36, 0, 0, 120}, {43, "Nosfet Aero", 30, 121, 5, 59},
    {44, "Nosfet Aeon", 36, 0, 0, 120}, {45, "Nosfet Xeno", 30, 121, 5, 59},
};

// Factory curve: the piecewise approximation used by the official app, with the last point moved
// to 4.125 V, where the app's full tables reach 100 %.
constexpr float SOC_VOLTS[] = {3.150f, 3.333f, 3.467f, 3.571f, 3.675f, 3.770f, 3.890f, 4.025f, 4.125f};
constexpr float SOC_PERCENT[] = {0, 13, 25, 38, 50, 63, 75, 87, 100};
constexpr size_t SOC_POINTS = sizeof(SOC_VOLTS) / sizeof(SOC_VOLTS[0]);

}  // namespace

uint32_t crc32(const uint8_t *data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++)
      crc = (crc >> 1) ^ (0xEDB88320 & (0 - (crc & 1)));
  }
  return ~crc;
}

void FrameAssembler::clear() {
  this->len_ = 0;
  this->consumed_ = 0;
}

void FrameAssembler::drop_(size_t count) {
  std::memmove(this->buffer_.data(), this->buffer_.data() + count, this->len_ - count);
  this->len_ -= count;
}

void FrameAssembler::push(const uint8_t *data, size_t len) {
  this->drop_(this->consumed_);
  this->consumed_ = 0;
  if (len > CAPACITY)
    return;
  if (len > CAPACITY - this->len_)
    this->len_ = 0;  // the stream is not being parsed; start over rather than keep stale bytes
  std::memcpy(this->buffer_.data() + this->len_, data, len);
  this->len_ += len;
}

bool FrameAssembler::next(const uint8_t **frame, size_t *len) {
  this->drop_(this->consumed_);
  this->consumed_ = 0;
  while (true) {
    // Find the header; keep a trailing partial header for the next notification.
    size_t start = 0;
    while (start < this->len_) {
      const size_t available = this->len_ - start;
      const size_t compare = available < sizeof(HEADER) ? available : sizeof(HEADER);
      if (std::memcmp(this->buffer_.data() + start, HEADER, compare) == 0)
        break;
      start++;
    }
    this->drop_(start);
    if (this->len_ < 4)
      return false;
    const uint8_t length = this->buffer_[3];
    const size_t total = static_cast<size_t>(length) + 4;
    if (total < MIN_FRAME_SIZE) {
      this->drop_(1);  // not a frame: a real one is never this short
      continue;
    }
    if (this->len_ < total)
      return false;
    if (length >= CRC_MIN_LEN && crc32(this->buffer_.data(), length) != (static_cast<uint32_t>(u16(&this->buffer_[length])) << 16 |
                                                                        u16(&this->buffer_[length + 2]))) {
      // The header may be a coincidence inside another frame, so its length cannot be trusted.
      this->drop_(1);
      continue;
    }
    *frame = this->buffer_.data();
    *len = total;
    this->consumed_ = total;
    return true;
  }
}

bool decode_common(const uint8_t *frame, size_t len, Common *out) {
  if (len < MIN_FRAME_SIZE)
    return false;
  out->voltage = u16(frame + 4) / 100.0f;
  out->speed = s16(frame + 6, 10.0f);
  out->trip_distance = u32_word_swapped(frame + 8);
  out->total_distance = u32_word_swapped(frame + 12);
  out->phase_current = s16(frame + 16, 10.0f);
  out->temperature = s16(frame + 18, 100.0f);
  out->auto_off = u16(frame + 20);
  out->charging = (frame[23] & 0x01) != 0;
  const uint16_t version = u16(frame + 28);
  out->version = static_cast<uint32_t>(frame[30]) << 16 | version;
  out->model_id = version / 1000;
  out->pitch = s16(frame + 32, 100.0f);
  out->pwm = u16(frame + 34) / 100.0f;
  out->has_page = page_of(frame, len, &out->page);
  return true;
}

bool decode_live(const uint8_t *frame, size_t len, Live *out) {
  uint8_t page;
  if (!page_of(frame, len, &page) || (page != PAGE_LIVE && page != PAGE_LIVE_ALT) || len < 73)
    return false;
  out->controller_temperature = s16(frame + 59, 100.0f);
  out->left_current = s16(frame + 69, 100.0f);
  out->right_current = s16(frame + 71, 100.0f);
  return true;
}

bool decode_cells(const uint8_t *frame, size_t len, Cells *out) {
  uint8_t page;
  if (!page_of(frame, len, &page))
    return false;
  size_t offset;
  switch (page & 0x03) {
    case 1:
      out->first = 0;
      offset = 53;
      break;
    case 2:
      out->first = 15;
      offset = 53;
      break;
    case 3:
      out->first = 30;
      offset = 59;
      break;
    default:
      return false;
  }
  if (page > PAGE_RIGHT_TEMPERATURES)
    return false;
  out->pack = page >= PAGE_LIVE_ALT ? 1 : 0;
  // Cells stop where the CRC starts.
  const size_t payload_end = frame[3];
  if (payload_end > len || payload_end < offset)
    return false;
  size_t count = (payload_end - offset) / 2;
  const size_t limit = (page & 0x03) == 3 ? out->millivolts.size() : 15;
  if (count > limit)
    count = limit;
  out->count = static_cast<uint8_t>(count);
  for (size_t i = 0; i < count; i++)
    out->millivolts[i] = u16(frame + offset + 2 * i);
  out->cells_in_pack = 0;
  out->wheel_soc = page == PAGE_LEFT_CELLS_2 && frame[50] <= 100 ? static_cast<int8_t>(frame[50]) : -1;
  if ((page & 0x03) == 1 && frame[52] >= 2 && frame[52] <= 120)
    out->cells_in_pack = frame[52];
  return true;
}

bool decode_temperatures(const uint8_t *frame, size_t len, Temperatures *out) {
  uint8_t page;
  if (!page_of(frame, len, &page) || (page != PAGE_LEFT_TEMPERATURES && page != PAGE_RIGHT_TEMPERATURES) ||
      len < 59)
    return false;
  out->pack = page == PAGE_RIGHT_TEMPERATURES ? 1 : 0;
  for (size_t i = 0; i < out->celsius.size(); i++)
    out->celsius[i] = s16(frame + 47 + 2 * i, 100.0f);
  return true;
}

bool decode_settings(const uint8_t *frame, size_t len, Settings *out) {
  uint8_t page;
  if (!page_of(frame, len, &page) || page != PAGE_SETTINGS || len < 66)
    return false;
  out->has_headlight = frame[47] != NOT_SUPPORTED;
  out->headlight = frame[47] != 0x00;  // Nosfet reports 3 for a headlight switched on by a command
  out->charge_limit = frame[64];
  out->charge_base = frame[65];
  return true;
}

const Model *find_model(uint16_t model_id) {
  for (const auto &model : MODELS) {
    if (model.id == model_id)
      return &model;
  }
  return nullptr;
}

uint8_t charge_base(uint8_t reported, const Model *model) {
  if (reported != 0x00 && reported != NOT_SUPPORTED)
    return reported;
  return model != nullptr ? model->charge_base : 0;
}

float soc_from_cell_voltage(float volts) {
  if (volts <= SOC_VOLTS[0])
    return 0.0f;
  for (size_t i = 1; i < SOC_POINTS; i++) {
    if (volts < SOC_VOLTS[i]) {
      const float span = (volts - SOC_VOLTS[i - 1]) / (SOC_VOLTS[i] - SOC_VOLTS[i - 1]);
      return SOC_PERCENT[i - 1] + span * (SOC_PERCENT[i] - SOC_PERCENT[i - 1]);
    }
  }
  return 100.0f;
}

void format_version(uint32_t version, char *out) {
  version %= 1000000;
  std::snprintf(out, 9, "%03u.%u.%02u", static_cast<unsigned>(version / 1000),
                static_cast<unsigned>(version / 100 % 10), static_cast<unsigned>(version % 100));
}

Command build_headlight(bool on, bool legacy_pair) {
  Command cmd{};
  if (legacy_pair)
    append_setting(&cmd, true, 0x01, 0, 1, on ? 1 : 0);
  append_setting(&cmd, false, 0x01, 0x00, 1, on ? 1 : 0);
  return cmd;
}

Command build_trip_reset(bool legacy_pair) {
  Command cmd{};
  if (legacy_pair) {
    // The legacy half is a fixed 7-byte body with the value at byte 6.
    const uint8_t legacy[] = {0x4C, 0x6B, 0x41, 0x70, 0x0D, 0x00, 0x01};
    std::memcpy(cmd.data.data(), legacy, sizeof(legacy));
    cmd.len = sizeof(legacy);
    append_crc(&cmd, 0);
  }
  append_setting(&cmd, false, 0x00, 0x02, 1, 1);
  return cmd;
}

Command build_beep(bool legacy_pair) {
  Command cmd{};
  if (legacy_pair)
    append_setting(&cmd, true, 0x00, 0, 2, 1);
  append_setting(&cmd, false, 0x00, 0x00, 2, 1);
  return cmd;
}

Command build_time_sync(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second,
                        int8_t zone_hours) {
  Command cmd{};
  if (year < 2000 || year > 2099 || zone_hours < -12 || zone_hours > 12)
    return cmd;
  const uint8_t frame[] = {0x4C, 0x64, 0x41, 0x70, 0x12, 0x00, 0x05, static_cast<uint8_t>(year - 2000),
                           month, day, hour, minute, second, static_cast<uint8_t>(zone_hours)};
  std::memcpy(cmd.data.data(), frame, sizeof(frame));
  cmd.len = sizeof(frame);
  append_crc(&cmd, 0);
  return cmd;
}

Command build_tone(uint8_t duration, uint8_t volume) {
  Command cmd{};
  if (duration < 1 || duration > 9 || volume < 1 || volume > 9)
    return cmd;
  // The frame is addressed to the beep slot and carries "leave unchanged" there: firmware that
  // read the value differently could only beep.
  append_setting(&cmd, false, static_cast<uint8_t>(duration * 10 + volume), 0x00, 2, NOT_SUPPORTED);
  return cmd;
}

Command build_charge_limit(uint8_t value) {
  Command cmd{};
  if (value <= 120)
    append_setting(&cmd, false, 0x01, 0x02, 17, value);
  return cmd;
}

}  // namespace esphome::euc_leaperkim

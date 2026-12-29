#include "protocol.h"

#include <cmath>
#include <cstring>

namespace esphome::euc_inmotion {

namespace {

constexpr uint8_t FLAGS_IDENTIFY = 0x11;
constexpr uint8_t FLAGS_DEFAULT = 0x14;
constexpr uint8_t CMD_IDENTIFY = 0x02;
constexpr uint8_t CMD_REAL_TIME = 0x04;
constexpr uint8_t CMD_TOTAL_STATISTICS = 0x11;
constexpr uint8_t CMD_CONTROL = 0x60;
constexpr uint8_t RESPONSE = 0x80;
constexpr uint8_t SELECT_CAR_TYPE = 0x01;
constexpr uint8_t SELECT_VERSIONS = 0x06;
constexpr uint8_t COMPONENT_MAIN_BOARD = 0x21;
constexpr size_t VERSION_RECORD_SIZE = 9;
constexpr uint8_t SOUND_HORN = 0x18;
constexpr uint8_t STATE_CHARGING = 0x80;

uint16_t u16(const uint8_t *p) { return static_cast<uint16_t>(p[0] | p[1] << 8); }
int16_t s16(const uint8_t *p) { return static_cast<int16_t>(u16(p)); }
uint32_t u32(const uint8_t *p) { return static_cast<uint32_t>(u16(p)) | static_cast<uint32_t>(u16(p + 2)) << 16; }

// 0x00 marks a sensor that is not fitted.
float temperature(uint8_t raw) { return raw == 0 ? NAN : static_cast<int8_t>(raw) + 80.0f; }

bool is_response(const Frame &frame, uint8_t flags, uint8_t command) {
  return frame.flags() == flags && frame.command() == (command | RESPONSE);
}

// None of the frames built here contains AA or A5 after the preamble, so nothing is escaped.
Command build(uint8_t flags, uint8_t command, std::initializer_list<uint8_t> data) {
  Command cmd{};
  cmd.data[0] = 0xAA;
  cmd.data[1] = 0xAA;
  cmd.data[2] = flags;
  cmd.data[3] = static_cast<uint8_t>(data.size() + 1);
  cmd.data[4] = command;
  cmd.len = 5;
  for (uint8_t byte : data)
    cmd.data[cmd.len++] = byte;
  uint8_t check = 0;
  for (size_t i = 2; i < cmd.len; i++)
    check ^= cmd.data[i];
  cmd.data[cmd.len++] = check;
  return cmd;
}

}  // namespace

void FrameAssembler::clear() {
  this->size_ = 0;
  this->aa_run_ = 0;
  this->escaped_ = false;
  this->active_ = false;
}

bool FrameAssembler::feed(uint8_t byte, Frame *frame) {
  if (this->escaped_) {
    this->escaped_ = false;  // the byte is literal, whatever its value
  } else if (byte == 0xA5) {
    this->escaped_ = true;
    this->aa_run_ = 0;
    return false;
  } else if (byte == 0xAA) {  // a bare AA is always part of a preamble
    if (this->aa_run_ < 2)
      this->aa_run_++;
    this->active_ = this->aa_run_ >= 2;
    this->size_ = 0;
    return false;
  }
  this->aa_run_ = 0;
  if (!this->active_)
    return false;

  this->body_[this->size_++] = byte;
  if (this->size_ < 2)
    return false;
  if (this->body_[1] == 0) {
    this->active_ = false;
    return false;
  }
  if (this->size_ != static_cast<size_t>(this->body_[1]) + 3)
    return false;
  this->active_ = false;
  uint8_t check = 0;
  for (size_t i = 0; i < this->size_; i++)
    check ^= this->body_[i];
  if (check != 0)
    return false;
  frame->body = this->body_.data();
  frame->size = this->size_;
  return true;
}

bool decode_car_type(const Frame &frame, CarType *out) {
  if (!is_response(frame, FLAGS_IDENTIFY, CMD_IDENTIFY) || frame.data_size() < 4 || frame.data()[0] != SELECT_CAR_TYPE)
    return false;
  out->series = frame.data()[2];
  out->type = frame.data()[3];
  return true;
}

bool decode_main_version(const Frame &frame, Version *out) {
  if (!is_response(frame, FLAGS_IDENTIFY, CMD_IDENTIFY) || frame.data_size() < 1 || frame.data()[0] != SELECT_VERSIONS)
    return false;
  for (size_t at = 1; at + VERSION_RECORD_SIZE <= frame.data_size(); at += VERSION_RECORD_SIZE) {
    const uint8_t *record = frame.data() + at;
    if (record[0] != COMPONENT_MAIN_BOARD)
      continue;
    out->patch = u16(record + 1);
    out->minor = record[3];
    out->major = record[4];
    return true;
  }
  return false;
}

bool decode_real_time(const Frame &frame, const Version &version, RealTime *out) {
  if (!is_response(frame, FLAGS_DEFAULT, CMD_REAL_TIME))
    return false;
  const uint8_t *d = frame.data();
  const size_t size = frame.data_size();
  const bool new_layout = version.is_new_layout();
  // Checked before anything is stored: a rejected frame must leave the previous values alone.
  if (new_layout ? size != 68 : size != 48 && size != 50)
    return false;
  out->voltage = u16(d) / 100.0f;
  out->current = s16(d + 2) / 100.0f;
  out->speed = s16(d + 4) / 100.0f;
  if (new_layout) {
    out->power = s16(d + 10);
    out->battery = u16(d + 28) / 100.0f;
    out->mosfet_temperature = temperature(d[42]);
    out->board_temperature = temperature(d[45]);
    out->charging = (d[56] & STATE_CHARGING) != 0;
    return true;
  }
  out->power = s16(d + 8);
  out->battery = d[16] & 0x7F;
  out->mosfet_temperature = temperature(d[17]);
  out->board_temperature = temperature(d[20]);
  out->charging = (d[size == 50 ? 38 : 36] & STATE_CHARGING) != 0;
  return true;
}

bool decode_total_distance(const Frame &frame, float *out) {
  if (!is_response(frame, FLAGS_DEFAULT, CMD_TOTAL_STATISTICS) || frame.data_size() < 4)
    return false;
  *out = u32(frame.data()) / 100.0f;
  return true;
}

Command build_get_car_type() { return build(FLAGS_IDENTIFY, CMD_IDENTIFY, {SELECT_CAR_TYPE}); }
Command build_get_versions() { return build(FLAGS_IDENTIFY, CMD_IDENTIFY, {SELECT_VERSIONS}); }
Command build_get_real_time() { return build(FLAGS_DEFAULT, CMD_REAL_TIME, {}); }
Command build_get_total_statistics() { return build(FLAGS_DEFAULT, CMD_TOTAL_STATISTICS, {}); }

Command build_headlight(bool on, const Version &version) {
  const uint8_t sub = version.is_new_layout() ? 0x50 : 0x40;
  return build(FLAGS_DEFAULT, CMD_CONTROL, {sub, static_cast<uint8_t>(on ? 1 : 0)});
}

Command build_beep(const Version &version) {
  const uint8_t sub = version.is_new_layout() ? 0x51 : 0x41;
  return build(FLAGS_DEFAULT, CMD_CONTROL, {sub, SOUND_HORN, 0x01});
}

}  // namespace esphome::euc_inmotion

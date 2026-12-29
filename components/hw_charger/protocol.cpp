#include "protocol.h"

#include <cstring>

namespace esphome::hw_charger {

namespace {

constexpr size_t VALUES_FRAME_SIZE = 49;
// Frame offsets of the CONFIG fields this project reads.
constexpr size_t CONFIG_OUTPUT_VOLTAGE = 2;
constexpr size_t CONFIG_OUTPUT_CURRENT = 6;
constexpr size_t CONFIG_MAX_VOLTAGE = 35;
constexpr size_t CONFIG_MAX_CURRENT_SINGLE = 39;
constexpr size_t CONFIG_AUTO_STOP = 43;
constexpr size_t CONFIG_SHUTDOWN_CURRENT = 44;
constexpr size_t CONFIG_MIN_FRAME_SIZE = CONFIG_SHUTDOWN_CURRENT + 5;

uint8_t checksum(const uint8_t *frame) {
  uint8_t sum = 0;
  for (size_t i = 1; i < frame[0]; i++)
    sum += frame[i];
  return sum;
}

float f32(const uint8_t *p) {
  float value;
  uint8_t bytes[4] = {p[0], p[1], p[2], p[3]};
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
  bytes[0] = p[3], bytes[1] = p[2], bytes[2] = p[1], bytes[3] = p[0];
#endif
  std::memcpy(&value, bytes, sizeof(value));
  return value;
}

Command request(uint8_t code) {
  Command cmd{};
  cmd.data = {0x02, code, code};
  cmd.len = 3;
  return cmd;
}

// `06 id b0 b1 b2 b3 CHK`: the form used for floats and, zero-padded, for flags.
Command write4(uint8_t id, const uint8_t *value) {
  Command cmd{};
  cmd.data[0] = 0x06;
  cmd.data[1] = id;
  std::memcpy(&cmd.data[2], value, 4);
  cmd.data[6] = checksum(cmd.data.data());
  cmd.len = 7;
  return cmd;
}

Command write_float(uint8_t id, float value) {
  uint8_t bytes[4];
  std::memcpy(bytes, &value, sizeof(bytes));
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
  const uint8_t swapped[4] = {bytes[3], bytes[2], bytes[1], bytes[0]};
  return write4(id, swapped);
#endif
  return write4(id, bytes);
}

Command write_flag(uint8_t id, uint8_t value) {
  const uint8_t bytes[4] = {value, 0, 0, 0};
  return write4(id, bytes);
}

}  // namespace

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
    this->len_ = 0;
  std::memcpy(this->buffer_.data() + this->len_, data, len);
  this->len_ += len;
}

bool FrameAssembler::next(const uint8_t **frame, size_t *len) {
  this->drop_(this->consumed_);
  this->consumed_ = 0;
  while (this->len_ > 0) {
    const uint8_t length = this->buffer_[0];
    if (length < 2) {
      this->drop_(1);  // a frame holds at least CMD and CHK
      continue;
    }
    const size_t total = static_cast<size_t>(length) + 1;
    if (this->len_ < total)
      return false;
    if (checksum(this->buffer_.data()) != this->buffer_[length]) {
      this->drop_(1);  // there is no preamble: resynchronise one byte at a time
      continue;
    }
    *frame = this->buffer_.data();
    *len = total;
    this->consumed_ = total;
    return true;
  }
  return false;
}

uint8_t code_of(const uint8_t *frame) { return frame[1]; }

bool decode_values(const uint8_t *frame, size_t len, Values *out) {
  if (len < VALUES_FRAME_SIZE || frame[1] != CODE_VALUES)
    return false;
  out->input_voltage = f32(frame + 2);
  out->input_current = f32(frame + 6);
  out->temperature = f32(frame + 14);
  out->temperature_2 = f32(frame + 18);
  out->output_voltage = f32(frame + 22);
  out->output_current = f32(frame + 26);
  out->efficiency = f32(frame + 34);
  out->output_on = frame[38] == 0;  // inverted on the wire
  out->charged_amp_hours = f32(frame + 39);
  out->charged_watt_hours = f32(frame + 43);
  out->module_count = frame[47];
  return true;
}

bool decode_config(const uint8_t *frame, size_t len, Config *out) {
  if (len < CONFIG_MIN_FRAME_SIZE || frame[1] != CODE_CONFIG)
    return false;
  out->output_voltage = f32(frame + CONFIG_OUTPUT_VOLTAGE);
  out->output_current = f32(frame + CONFIG_OUTPUT_CURRENT);
  out->max_voltage = f32(frame + CONFIG_MAX_VOLTAGE);
  out->max_current_single = f32(frame + CONFIG_MAX_CURRENT_SINGLE);
  out->auto_stop = frame[CONFIG_AUTO_STOP] != 0;
  out->shutdown_current = f32(frame + CONFIG_SHUTDOWN_CURRENT);
  return true;
}

bool decode_ack(const uint8_t *frame, size_t len, Ack *out) {
  if (len != 4)
    return false;
  out->id = frame[1];
  out->accepted = frame[2] == 0x01;
  return true;
}

bool decode_version(const uint8_t *frame, size_t len, uint8_t code, char *out, size_t size) {
  if (len < 4 || frame[1] != code || size == 0)
    return false;
  size_t count = len - 3;
  if (count > size - 1)
    count = size - 1;
  std::memcpy(out, frame + 2, count);
  out[count] = '\0';
  return true;
}

Command build_get_version() { return request(CODE_VERSION); }

Command build_get_hardware_version() { return request(CODE_HARDWARE_VERSION); }
Command build_get_config() { return request(CODE_CONFIG); }
Command build_get_values() { return request(CODE_VALUES); }

Command build_check_password(const char *md5_hex) {
  Command cmd{};
  if (std::strlen(md5_hex) != 32)
    return cmd;
  cmd.data[0] = 0x23;
  cmd.data[1] = CODE_CHECK_PASSWORD;
  std::memcpy(&cmd.data[2], md5_hex, 32);
  cmd.data[34] = 0x00;
  cmd.data[35] = checksum(cmd.data.data());
  cmd.len = 36;
  return cmd;
}

Command build_set_output_voltage(float volts) { return write_float(CODE_OUTPUT_VOLTAGE, volts); }
Command build_set_output_current(float amperes) { return write_float(CODE_OUTPUT_CURRENT, amperes); }
// Inverted on the wire: 0 switches the output on.
Command build_set_output(bool on) { return write_flag(CODE_OUTPUT_SWITCH, on ? 0 : 1); }
Command build_set_auto_stop(bool enabled) { return write_flag(CODE_AUTO_STOP, enabled ? 1 : 0); }

Command build_set_shutdown_current(float amperes) { return write_float(CODE_SHUTDOWN_CURRENT, amperes); }
Command build_clear_counters() { return write_flag(CODE_CLEAR_COUNTERS, 0); }

}  // namespace esphome::hw_charger

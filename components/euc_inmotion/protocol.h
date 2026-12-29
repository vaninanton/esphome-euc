#pragma once

// Inmotion V2 wire protocol (V11): frame reassembly, decoding and command encoding.
// Plain C++ with no ESP-IDF or ESPHome headers, so it builds and runs in host tests.
// Offsets and field meanings are documented in docs/protocols/inmotion-v2.md.

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::euc_inmotion {

/// A received frame without its preamble: flags, len, cmd, data, check.
struct Frame {
  const uint8_t *body;
  size_t size;

  uint8_t flags() const { return this->body[0]; }
  uint8_t command() const { return this->body[2]; }
  const uint8_t *data() const { return this->body + 3; }
  size_t data_size() const { return this->size - 4; }
};

/// Reassembles and unescapes frames from the notification byte stream, one byte at a time.
class FrameAssembler {
 public:
  /// Returns true when `byte` completes a frame with a valid checksum; `frame` then points into
  /// the assembler and stays valid until the next call.
  bool feed(uint8_t byte, Frame *frame);
  void clear();

 protected:
  std::array<uint8_t, 258> body_{};
  size_t size_{0};
  uint8_t aa_run_{0};
  bool escaped_{false};
  bool active_{false};
};

struct CarType {
  uint8_t series;
  uint8_t type;
  bool is_v11() const { return this->series == 6 && this->type == 1; }
};

struct Version {
  uint8_t major;
  uint8_t minor;
  uint16_t patch;
  /// Main board firmware 1.4 and later uses the new real-time layout and light commands.
  bool is_new_layout() const { return !(this->major < 2 && this->minor < 4); }
};

struct RealTime {
  float voltage;              // V
  float current;              // A, positive = discharge
  float speed;                // km/h
  float power;                // W, battery output
  float battery;              // %
  float mosfet_temperature;   // °C; NAN when the wheel reports no sensor
  float board_temperature;    // °C; NAN when the wheel reports no sensor
  bool charging;
};

bool decode_car_type(const Frame &frame, CarType *out);
/// Extracts the main board firmware version.
bool decode_main_version(const Frame &frame, Version *out);
/// V11 only. Fails when the data length does not match the layout selected by the version.
bool decode_real_time(const Frame &frame, const Version &version, RealTime *out);
/// Total distance in kilometres.
bool decode_total_distance(const Frame &frame, float *out);

struct Command {
  std::array<uint8_t, 12> data;
  size_t len;
};

Command build_get_car_type();
Command build_get_versions();
Command build_get_real_time();
Command build_get_total_statistics();
// The sub-commands differ between the two firmware generations.
Command build_headlight(bool on, const Version &version);
Command build_beep(const Version &version);

}  // namespace esphome::euc_inmotion

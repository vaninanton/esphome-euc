#pragma once

// HW Smart Charger wire protocol: frame reassembly, decoding and command encoding.
// Plain C++ with no ESP-IDF or ESPHome headers, so it builds and runs in host tests.
// Offsets and field meanings are documented in docs/protocols/hw-smart-charger.md.

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::hw_charger {

enum Code : uint8_t {
  CODE_VERSION = 0x01,
  CODE_CHECK_PASSWORD = 0x02,
  CODE_CONFIG = 0x05,
  CODE_VALUES = 0x06,
  CODE_OUTPUT_VOLTAGE = 0x07,
  CODE_OUTPUT_CURRENT = 0x08,
  CODE_OUTPUT_SWITCH = 0x0C,
  CODE_CLEAR_COUNTERS = 0x13,
  CODE_AUTO_STOP = 0x14,
  CODE_SHUTDOWN_CURRENT = 0x15,
  CODE_HARDWARE_VERSION = 0x1D,
};

/// Reassembles `[LEN][CMD][PAYLOAD][CHK]` frames from the notification byte stream.
class FrameAssembler {
 public:
  static constexpr size_t CAPACITY = 512;

  void push(const uint8_t *data, size_t len);
  /// Returns the next complete frame with a valid checksum, or false when more bytes are needed.
  /// The returned pointer stays valid until the next call to push() or next().
  bool next(const uint8_t **frame, size_t *len);
  void clear();

 protected:
  void drop_(size_t count);

  std::array<uint8_t, CAPACITY> buffer_{};
  size_t len_{0};
  size_t consumed_{0};
};

struct Values {
  float input_voltage;       // V
  float input_current;       // A
  float temperature;         // °C, primary sensor
  float temperature_2;       // °C, additional sensor ("Temp1" in the vendor app)
  float output_voltage;      // V
  float output_current;      // A
  float efficiency;          // %
  bool output_on;
  float charged_amp_hours;   // Ah
  float charged_watt_hours;  // Wh
  uint8_t module_count;
};

struct Config {
  float output_voltage;      // V, setpoint
  float output_current;      // A, setpoint
  float max_voltage;         // V, limit of this unit
  float max_current_single;  // A, limit per power module
  bool auto_stop;
  float shutdown_current;    // A; auto-stop switches the output off below it
};

/// Answer to a write or to a password check: three bytes after LEN.
struct Ack {
  uint8_t id;
  bool accepted;
};

uint8_t code_of(const uint8_t *frame);
bool decode_values(const uint8_t *frame, size_t len, Values *out);
bool decode_config(const uint8_t *frame, size_t len, Config *out);
bool decode_ack(const uint8_t *frame, size_t len, Ack *out);
/// Copies the text of a version answer into `out` (zero-terminated, truncated to `size`).
/// `code` is CODE_VERSION for the firmware or CODE_HARDWARE_VERSION for the board.
bool decode_version(const uint8_t *frame, size_t len, uint8_t code, char *out, size_t size);

struct Command {
  std::array<uint8_t, 40> data;
  size_t len;
};

Command build_get_version();
Command build_get_hardware_version();
Command build_get_config();
Command build_get_values();
/// `md5_hex` is the 32-character upper-case MD5 of the password.
Command build_check_password(const char *md5_hex);
Command build_set_output_voltage(float volts);
Command build_set_output_current(float amperes);
Command build_set_output(bool on);
Command build_set_auto_stop(bool enabled);
Command build_set_shutdown_current(float amperes);
Command build_clear_counters();

}  // namespace esphome::hw_charger

#pragma once

// Leaperkim (Veteran) / Nosfet wire protocol: frame reassembly, decoding and command encoding.
// Plain C++ with no ESP-IDF or ESPHome headers, so it builds and runs in host tests.
// Offsets and field meanings are documented in docs/protocols/leaperkim.md.

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::euc_leaperkim {

uint32_t crc32(const uint8_t *data, size_t len);

/// Reassembles frames from the notification byte stream.
class FrameAssembler {
 public:
  static constexpr size_t CAPACITY = 600;  // two maximum-size frames plus one notification

  void push(const uint8_t *data, size_t len);
  /// Returns the next complete, CRC-checked frame, or false when more bytes are needed.
  /// The returned pointer stays valid until the next call to push() or next().
  bool next(const uint8_t **frame, size_t *len);
  void clear();

 protected:
  void drop_(size_t count);

  std::array<uint8_t, CAPACITY> buffer_{};
  size_t len_{0};
  size_t consumed_{0};  // size of the frame handed out by the previous next()
};

/// Fields present in every frame.
struct Common {
  float voltage;              // V
  float speed;                // km/h
  uint32_t trip_distance;     // m
  uint32_t total_distance;    // m
  float phase_current;        // A
  float temperature;          // °C
  uint16_t auto_off;          // s; >= 900 means the timer is not running
  bool charging;
  uint32_t version;           // 24-bit, six decimal digits XXX.Y.ZZ
  uint16_t model_id;          // u16 version / 1000
  float pitch;                // °
  float pwm;                  // %
  bool has_page;
  uint8_t page;
};

// NAN in any signed field means the wheel does not implement it.
struct Live {
  float controller_temperature;  // °C
  float left_current;            // A
  float right_current;           // A
};

struct Cells {
  uint8_t pack;                  // 0 = left, 1 = right
  uint8_t first;                 // zero-based index of the first cell in `millivolts`
  uint8_t count;
  uint8_t cells_in_pack;         // 0 when the page does not carry it
  int8_t wheel_soc;              // percent computed by the wheel; -1 when the page does not carry it
  std::array<uint16_t, 18> millivolts;
};

struct Temperatures {
  uint8_t pack;
  std::array<float, 6> celsius;
};

struct Settings {
  bool has_headlight;
  bool headlight;
  uint8_t charge_limit;          // tenths of a volt above the base, 0..120
  uint8_t charge_base;           // V; 0 or 0x80 when the wheel does not report it
};

struct Model {
  uint16_t id;
  const char *name;
  uint8_t cells;
  uint8_t charge_base;           // V; 0 = unknown
  uint8_t charge_limit_min;      // accepted charge limit, tenths of a volt above the base
  uint8_t charge_limit_max;
};

enum Page : uint8_t {
  PAGE_LIVE = 0x00,
  PAGE_LEFT_CELLS_1 = 0x01,
  PAGE_LEFT_CELLS_2 = 0x02,
  PAGE_LEFT_TEMPERATURES = 0x03,
  PAGE_LIVE_ALT = 0x04,
  PAGE_RIGHT_CELLS_1 = 0x05,
  PAGE_RIGHT_CELLS_2 = 0x06,
  PAGE_RIGHT_TEMPERATURES = 0x07,
  PAGE_SETTINGS = 0x08,
};

// Decoders return false when the frame is too short for the structure or is a different page.
bool decode_common(const uint8_t *frame, size_t len, Common *out);
bool decode_live(const uint8_t *frame, size_t len, Live *out);
bool decode_cells(const uint8_t *frame, size_t len, Cells *out);
bool decode_temperatures(const uint8_t *frame, size_t len, Temperatures *out);
bool decode_settings(const uint8_t *frame, size_t len, Settings *out);

/// Returns nullptr for a model id that is not in the table.
const Model *find_model(uint16_t model_id);

/// Charge voltage base in volts, or 0 when it cannot be determined. The value reported by the
/// wheel wins; 0x00 and 0x80 mean "not reported" and fall back to the model table.
uint8_t charge_base(uint8_t reported, const Model *model);

/// State of charge in percent from the resting voltage of one cell (factory curve).
float soc_from_cell_voltage(float volts);

/// Writes "XXX.Y.ZZ" and a terminating zero; `out` must hold at least 9 bytes.
void format_version(uint32_t version, char *out);

/// An outgoing command; every frame in it ends with its own CRC.
struct Command {
  std::array<uint8_t, 32> data;
  size_t len;
};

// Lynx-class and Nosfet firmware act on the LdAp frame. `legacy_pair` puts the LkAp frame of
// older firmware in front of it; Lynx would act on both frames of such a pair.
Command build_headlight(bool on, bool legacy_pair);
Command build_trip_reset(bool legacy_pair);
Command build_beep(bool legacy_pair);
/// Sets the wheel's clock, which timestamps its event log. The fields are local time in the given
/// zone; `year` is the full year. Returns an empty command for a year outside 2000-2099 or a zone
/// outside -12..+12 hours.
Command build_time_sync(uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute, uint8_t second,
                        int8_t zone_hours);
/// A frame that changes nothing and only plays the confirmation sound of byte 5. `duration` and
/// `volume` are 1-9. Returns an empty command outside that range.
Command build_tone(uint8_t duration, uint8_t volume);

/// Pauses in milliseconds between the starts of the tones of the football chant rhythm:
/// two beats, three, four, two.
constexpr uint16_t CHANT_GAPS_MS[] = {700, 700, 350, 350, 700, 350, 350, 350, 350, 700};
constexpr size_t CHANT_TONES = sizeof(CHANT_GAPS_MS) / sizeof(CHANT_GAPS_MS[0]) + 1;
/// `value` is tenths of a volt above the charge base; the caller keeps it inside the range of the
/// model. Returns an empty command above 120, the largest value any model accepts.
Command build_charge_limit(uint8_t value);

}  // namespace esphome::euc_leaperkim

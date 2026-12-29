// Host tests for the Leaperkim / Nosfet protocol code. Run with tests/run.sh.
//
// Telemetry frames are built here from the layout in docs/protocols/leaperkim.md; command frames
// are compared with the byte sequences verified on real wheels (section 8.4 of that document).

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../components/euc_leaperkim/protocol.h"

using namespace esphome::euc_leaperkim;

static int failures = 0;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
      failures++; \
    } \
  } while (0)

static bool near(float a, float b) { return std::fabs(a - b) < 0.01f; }

static void put16(std::vector<uint8_t> &f, size_t at, uint16_t v) {
  f[at] = v >> 8;
  f[at + 1] = v & 0xFF;
}

// A frame of `total` bytes with a valid header, length and CRC, and the common payload of a
// stationary 36S wheel: 140.00 V, trip 1234 m, total 70000 m, version 005.0.13.
static std::vector<uint8_t> make_frame(size_t total, uint8_t page) {
  std::vector<uint8_t> f(total, 0x80);
  f[0] = 0xDC;
  f[1] = 0x5A;
  f[2] = 0x5C;
  f[3] = total - 4;
  put16(f, 4, 14000);
  put16(f, 6, 0xFFF6);            // -1.0 km/h
  put16(f, 8, 1234);              // trip, low word
  put16(f, 10, 0);
  put16(f, 12, 70000 & 0xFFFF);   // total, low word
  put16(f, 14, 70000 >> 16);
  put16(f, 16, 0xFF38);           // -20.0 A
  put16(f, 18, 2550);
  put16(f, 20, 120);
  f[22] = 0x00;
  f[23] = 0x01;
  put16(f, 28, 5013);
  f[30] = 0x00;
  put16(f, 32, 0xFF9C);           // -1.00 degree
  put16(f, 34, 1250);
  if (total > 46)
    f[46] = page;
  return f;
}

static void seal(std::vector<uint8_t> &f) {
  const size_t length = f[3];
  const uint32_t crc = crc32(f.data(), length);
  f[length] = crc >> 24;
  f[length + 1] = crc >> 16;
  f[length + 2] = crc >> 8;
  f[length + 3] = crc;
}

static bool equals(const Command &cmd, std::initializer_list<uint8_t> expected) {
  return cmd.len == expected.size() && std::memcmp(cmd.data.data(), expected.begin(), cmd.len) == 0;
}

static void test_crc() {
  const char *text = "123456789";
  CHECK(crc32(reinterpret_cast<const uint8_t *>(text), 9) == 0xCBF43926);
}

static void test_common() {
  auto f = make_frame(77, PAGE_LIVE);
  seal(f);
  Common c{};
  CHECK(decode_common(f.data(), f.size(), &c));
  CHECK(near(c.voltage, 140.0f));
  CHECK(near(c.speed, -1.0f));
  CHECK(c.trip_distance == 1234);
  CHECK(c.total_distance == 70000);
  CHECK(near(c.phase_current, -20.0f));
  CHECK(near(c.temperature, 25.5f));
  CHECK(c.auto_off == 120);
  CHECK(c.charging);
  CHECK(c.version == 5013);
  CHECK(c.model_id == 5);
  CHECK(near(c.pitch, -1.0f));
  CHECK(near(c.pwm, 12.5f));
  CHECK(c.has_page && c.page == PAGE_LIVE);
  CHECK(!decode_common(f.data(), 35, &c));
}

static void test_nosfet_version() {
  auto f = make_frame(77, PAGE_LIVE);
  put16(f, 28, 43254);
  f[30] = 0x07;
  Common c{};
  CHECK(decode_common(f.data(), f.size(), &c));
  CHECK(c.model_id == 43);
  CHECK(c.version == 502006);
  char text[9];
  format_version(c.version, text);
  CHECK(std::strcmp(text, "502.0.06") == 0);
  format_version(5013, text);
  CHECK(std::strcmp(text, "005.0.13") == 0);
}

static void test_pages() {
  auto live = make_frame(77, PAGE_LIVE_ALT);
  put16(live, 59, 3120);
  put16(live, 69, 0xFF9C);  // -1.00 A
  put16(live, 71, 250);
  Live l{};
  CHECK(decode_live(live.data(), live.size(), &l));
  CHECK(near(l.controller_temperature, 31.2f));
  CHECK(near(l.left_current, -1.0f));
  CHECK(near(l.right_current, 2.5f));

  auto cells = make_frame(87, PAGE_RIGHT_CELLS_1);
  cells[52] = 36;
  for (int i = 0; i < 15; i++)
    put16(cells, 53 + 2 * i, 3900 + i);
  Cells c{};
  CHECK(decode_cells(cells.data(), cells.size(), &c));
  CHECK(c.pack == 1 && c.first == 0 && c.count == 15 && c.cells_in_pack == 36);
  CHECK(c.millivolts[0] == 3900 && c.millivolts[14] == 3914);
  CHECK(!decode_live(cells.data(), cells.size(), &l));

  cells[46] = PAGE_LEFT_CELLS_2;
  CHECK(decode_cells(cells.data(), cells.size(), &c));
  CHECK(c.pack == 0 && c.first == 15 && c.count == 15 && c.cells_in_pack == 0);
  CHECK(c.wheel_soc == -1);  // 0x80: the wheel does not compute it
  cells[50] = 87;
  CHECK(decode_cells(cells.data(), cells.size(), &c) && c.wheel_soc == 87);
  cells[46] = PAGE_RIGHT_CELLS_2;
  CHECK(decode_cells(cells.data(), cells.size(), &c) && c.wheel_soc == -1);

  auto temps = make_frame(99, PAGE_LEFT_TEMPERATURES);
  for (int i = 0; i < 6; i++)
    put16(temps, 47 + 2 * i, 2000 + 100 * i);
  put16(temps, 59, 4001);
  Temperatures t{};
  CHECK(decode_temperatures(temps.data(), temps.size(), &t));
  CHECK(t.pack == 0 && near(t.celsius[0], 20.0f) && near(t.celsius[5], 25.0f));
  CHECK(decode_cells(temps.data(), temps.size(), &c));
  CHECK(c.first == 30 && c.count == 18 && c.millivolts[0] == 4001);

  auto settings = make_frame(75, PAGE_SETTINGS);
  settings[47] = 0x01;
  settings[64] = 20;
  settings[65] = 145;
  Settings s{};
  CHECK(decode_settings(settings.data(), settings.size(), &s));
  CHECK(s.has_headlight && s.headlight && s.charge_limit == 20 && s.charge_base == 145);
  CHECK(!decode_cells(settings.data(), settings.size(), &c));
  settings[47] = 0x03;  // Nosfet, headlight switched on by a command
  CHECK(decode_settings(settings.data(), settings.size(), &s) && s.headlight);
  settings[47] = 0x00;
  CHECK(decode_settings(settings.data(), settings.size(), &s) && s.has_headlight && !s.headlight);
}

// make_frame() fills everything it does not set with 0x80, the "not implemented" marker.
static void test_not_supported() {
  auto live = make_frame(77, PAGE_LIVE);
  Live l{};
  CHECK(decode_live(live.data(), live.size(), &l));
  CHECK(std::isnan(l.controller_temperature) && std::isnan(l.left_current) && std::isnan(l.right_current));

  auto temps = make_frame(99, PAGE_RIGHT_TEMPERATURES);
  put16(temps, 47, 2100);
  Temperatures t{};
  CHECK(decode_temperatures(temps.data(), temps.size(), &t));
  CHECK(near(t.celsius[0], 21.0f) && std::isnan(t.celsius[1]));

  auto settings = make_frame(75, PAGE_SETTINGS);
  Settings s{};
  CHECK(decode_settings(settings.data(), settings.size(), &s));
  CHECK(!s.has_headlight);
}

static void test_models() {
  CHECK(find_model(5) != nullptr && find_model(5)->cells == 36);
  CHECK(find_model(43) != nullptr && find_model(43)->cells == 30);
  CHECK(find_model(99) == nullptr);
  CHECK(charge_base(145, find_model(43)) == 145);
  CHECK(charge_base(0x80, find_model(43)) == 121);
  CHECK(charge_base(0x00, find_model(45)) == 121);
  CHECK(charge_base(0x80, find_model(4)) == 0);
  CHECK(charge_base(0x00, nullptr) == 0);
}

static void test_soc() {
  CHECK(near(soc_from_cell_voltage(3.0f), 0.0f));
  CHECK(near(soc_from_cell_voltage(3.150f), 0.0f));
  CHECK(near(soc_from_cell_voltage(3.675f), 50.0f));
  CHECK(near(soc_from_cell_voltage(4.125f), 100.0f));
  CHECK(near(soc_from_cell_voltage(4.2f), 100.0f));
  const float mid = soc_from_cell_voltage(140.0f / 36);
  CHECK(mid > 73.0f && mid < 76.0f);
}

static void test_assembler() {
  auto a = make_frame(77, PAGE_LIVE);
  auto b = make_frame(87, PAGE_LEFT_CELLS_1);
  seal(a);
  seal(b);
  std::vector<uint8_t> stream = {0x00, 0xDC, 0x5A};  // noise, including a partial header
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), b.begin(), b.end());

  FrameAssembler assembler;
  const uint8_t *frame;
  size_t len;
  std::vector<size_t> sizes;
  for (size_t at = 0; at < stream.size(); at += 20) {
    const size_t chunk = stream.size() - at < 20 ? stream.size() - at : 20;
    assembler.push(stream.data() + at, chunk);
    while (assembler.next(&frame, &len))
      sizes.push_back(len);
  }
  CHECK(sizes.size() == 2 && sizes[0] == 77 && sizes[1] == 87);

  // A frame with a broken CRC is skipped without swallowing the good frame behind it.
  auto broken = a;
  broken[10] ^= 0xFF;
  assembler.clear();
  assembler.push(broken.data(), broken.size());
  assembler.push(b.data(), b.size());
  sizes.clear();
  while (assembler.next(&frame, &len))
    sizes.push_back(len);
  CHECK(sizes.size() == 1 && sizes[0] == 87);

  // Short frames carry no CRC.
  auto legacy = make_frame(36, 0);
  assembler.clear();
  assembler.push(legacy.data(), legacy.size());
  CHECK(assembler.next(&frame, &len) && len == 36);
  CHECK(!assembler.next(&frame, &len));
}

static void test_commands() {
  CHECK(equals(build_headlight(true, false),
               {0x4C, 0x64, 0x41, 0x70, 0x0D, 0x01, 0x00, 0x80, 0x01, 0x6F, 0xF8, 0x32, 0xF9}));
  CHECK(equals(build_trip_reset(false),
               {0x4C, 0x64, 0x41, 0x70, 0x0D, 0x00, 0x02, 0x80, 0x01, 0xD4, 0xC0, 0x81, 0xF2}));
  CHECK(equals(build_beep(false), {0x4C, 0x64, 0x41, 0x70, 0x0E, 0x00, 0x00, 0x80, 0x80, 0x01, 0xF8, 0x67, 0x9F, 0x85}));
  CHECK(equals(build_headlight(true, true), {0x4C, 0x6B, 0x41, 0x70, 0x0D, 0x01, 0x80, 0x80, 0x01, 0x57, 0xED, 0x3B, 0xD5,
                                       0x4C, 0x64, 0x41, 0x70, 0x0D, 0x01, 0x00, 0x80, 0x01, 0x6F, 0xF8, 0x32, 0xF9}));
  CHECK(equals(build_headlight(false, true), {0x4C, 0x6B, 0x41, 0x70, 0x0D, 0x01, 0x80, 0x80, 0x00, 0x20, 0xEA, 0x0B, 0x43,
                                        0x4C, 0x64, 0x41, 0x70, 0x0D, 0x01, 0x00, 0x80, 0x00, 0x18, 0xFF, 0x02, 0x6F}));
  CHECK(equals(build_trip_reset(true), {0x4C, 0x6B, 0x41, 0x70, 0x0D, 0x00, 0x01, 0x0D, 0x87, 0x4D, 0x4A,
                                    0x4C, 0x64, 0x41, 0x70, 0x0D, 0x00, 0x02, 0x80, 0x01, 0xD4, 0xC0, 0x81, 0xF2}));
  CHECK(equals(build_beep(true), {0x4C, 0x6B, 0x41, 0x70, 0x0E, 0x00, 0x80, 0x80, 0x80, 0x01, 0xCA, 0x87, 0xE6, 0x6F,
                              0x4C, 0x64, 0x41, 0x70, 0x0E, 0x00, 0x00, 0x80, 0x80, 0x01, 0xF8, 0x67, 0x9F, 0x85}));
  CHECK(equals(build_charge_limit(20),
               {0x4C, 0x64, 0x41, 0x70, 0x1D, 0x01, 0x02, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
                0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x14, 0x58, 0x9D, 0xFC, 0x0E}));
  CHECK(equals(build_charge_limit(62),
               {0x4C, 0x64, 0x41, 0x70, 0x1D, 0x01, 0x02, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
                0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x3E, 0x83, 0x26, 0x35, 0xD8}));
  CHECK(build_charge_limit(121).len == 0);
  CHECK(equals(build_tone(1, 1), {0x4C, 0x64, 0x41, 0x70, 0x0E, 0x0B, 0x00, 0x80, 0x80, 0x80, 0x15, 0x08, 0x1D, 0x22}));
  CHECK(build_tone(0, 1).len == 0);
  CHECK(build_tone(1, 0).len == 0);
  CHECK(build_tone(12, 1).len == 0);
  CHECK(equals(build_time_sync(2026, 12, 29, 20, 30, 15, 5), {0x4C, 0x64, 0x41, 0x70, 0x12, 0x00, 0x05, 0x1A, 0x0C, 0x1D,
                                                              0x14, 0x1E, 0x0F, 0x05, 0x58, 0xCF, 0xAF, 0x34}));
  CHECK(equals(build_time_sync(2026, 1, 2, 3, 4, 5, -5), {0x4C, 0x64, 0x41, 0x70, 0x12, 0x00, 0x05, 0x1A, 0x01, 0x02,
                                                          0x03, 0x04, 0x05, 0xFB, 0x7A, 0x74, 0xC2, 0xA8}));
  CHECK(build_time_sync(1999, 1, 1, 0, 0, 0, 0).len == 0);
  CHECK(build_time_sync(2026, 1, 1, 0, 0, 0, 13).len == 0);
}

int main() {
  test_crc();
  test_common();
  test_nosfet_version();
  test_pages();
  test_not_supported();
  test_models();
  test_soc();
  test_assembler();
  test_commands();
  if (failures == 0)
    std::printf("leaperkim: all tests passed\n");
  return failures == 0 ? 0 : 1;
}

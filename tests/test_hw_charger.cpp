// Host tests for the HW Smart Charger protocol code. Run with tests/run.sh.
//
// The VALUES frame and the command frames are the ones recorded from a real charger and listed
// in docs/protocols/hw-smart-charger.md. The CONFIG frame is captured too, with the device name and
// the calibration coefficients replaced.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../components/hw_charger/protocol.h"

using namespace esphome::hw_charger;

static int failures = 0;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
      failures++; \
    } \
  } while (0)

static bool near(float a, float b) { return std::fabs(a - b) < 0.001f; }

static const std::vector<uint8_t> VALUES_FRAME = {
    0x30, 0x06, 0x00, 0xB0, 0x67, 0x43, 0x9D, 0xAD, 0x66, 0x3E, 0x00, 0xE1, 0x47, 0x42, 0x00, 0x80, 0xC3,
    0x41, 0x00, 0x00, 0xC8, 0x41, 0xDA, 0xF0, 0x15, 0x43, 0x00, 0x80, 0x9A, 0x3E, 0xFB, 0x8B, 0xF3, 0x41,
    0x00, 0xA8, 0xAC, 0x42, 0x00, 0x52, 0x74, 0x01, 0x40, 0xC5, 0xEE, 0x96, 0x43, 0x01, 0xA3};

static const std::vector<uint8_t> CONFIG_FRAME = {
    0x69, 0x05, 0x33, 0x33, 0x17, 0x43, 0x00, 0x00, 0x20, 0x41, 0x00, 0x00, 0x54, 0x42, 0x00, 0x00, 0x20,
    0x41, 0x00, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x80,
    0x3F, 0x00, 0x00, 0x32, 0x43, 0x00, 0x00, 0x90, 0x41, 0x00, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x4B, 0x00,
    0x50, 0x28, 0x37, 0x48, 0x57, 0x43, 0x44, 0x51, 0x42, 0x4C, 0x45, 0x5F, 0x4E, 0x49, 0x55, 0x42, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x33, 0x33, 0x17, 0x43, 0x00, 0x00, 0x00,
    0x40, 0x01, 0x03, 0x02, 0x00, 0x00, 0x60, 0x09, 0x65, 0x6E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x04, 0x38};

static bool equals(const Command &cmd, std::initializer_list<uint8_t> expected) {
  return cmd.len == expected.size() && std::memcmp(cmd.data.data(), expected.begin(), cmd.len) == 0;
}

static void seal(std::vector<uint8_t> &f) {
  uint8_t sum = 0;
  for (size_t i = 1; i + 1 < f.size(); i++)
    sum += f[i];
  f.back() = sum;
}

static void test_values() {
  Values v{};
  CHECK(decode_values(VALUES_FRAME.data(), VALUES_FRAME.size(), &v));
  CHECK(near(v.input_voltage, 231.688f));
  CHECK(near(v.input_current, 0.225f));
  CHECK(near(v.temperature, 24.438f));
  CHECK(near(v.temperature_2, 25.0f));
  CHECK(near(v.output_voltage, 149.941f));
  CHECK(near(v.output_current, 0.302f));
  CHECK(near(v.efficiency, 86.328f));
  CHECK(v.output_on);
  CHECK(near(v.charged_amp_hours, 2.023f));
  CHECK(near(v.charged_watt_hours, 301.865f));
  CHECK(v.module_count == 1);
  CHECK(!decode_values(VALUES_FRAME.data(), 48, &v));
}

static void test_config() {
  Config c{};
  CHECK(decode_config(CONFIG_FRAME.data(), CONFIG_FRAME.size(), &c));
  CHECK(near(c.output_voltage, 151.2f) && near(c.output_current, 10.0f));
  CHECK(near(c.max_voltage, 178.0f) && near(c.max_current_single, 18.0f));
  CHECK(!c.auto_stop);
  CHECK(near(c.shutdown_current, 0.5f));

  // The capture has auto-stop off; the same frame with it on.
  std::vector<uint8_t> f = CONFIG_FRAME;
  f[43] = 1;
  seal(f);
  CHECK(decode_config(f.data(), f.size(), &c) && c.auto_stop);

  FrameAssembler assembler;
  const uint8_t *frame;
  size_t len;
  assembler.push(CONFIG_FRAME.data(), CONFIG_FRAME.size());
  CHECK(assembler.next(&frame, &len) && len == 106 && code_of(frame) == CODE_CONFIG);
}

static void test_assembler() {
  const std::vector<uint8_t> ack = {0x03, 0x07, 0x01, 0x08};
  const std::vector<uint8_t> version = {0x0B, 0x01, 0x74, 0x70, 0x73, 0x5F, 0x32, 0x2E, 0x32, 0x2E, 0x34, 0xAB};
  std::vector<uint8_t> stream = {0x00, 0x05};  // noise
  stream.insert(stream.end(), VALUES_FRAME.begin(), VALUES_FRAME.end());
  stream.insert(stream.end(), ack.begin(), ack.end());
  stream.insert(stream.end(), version.begin(), version.end());

  FrameAssembler assembler;
  const uint8_t *frame;
  size_t len;
  std::vector<uint8_t> codes;
  char text[16];
  Ack a{};
  for (size_t at = 0; at < stream.size(); at += 20) {
    const size_t chunk = stream.size() - at < 20 ? stream.size() - at : 20;
    assembler.push(stream.data() + at, chunk);
    while (assembler.next(&frame, &len)) {
      codes.push_back(code_of(frame));
      if (decode_ack(frame, len, &a))
        CHECK(a.id == 0x07 && a.accepted);
      if (decode_version(frame, len, CODE_VERSION, text, sizeof(text)))
        CHECK(std::strcmp(text, "tps_2.2.4") == 0);
    }
  }
  CHECK(codes.size() == 3 && codes[0] == 0x06 && codes[1] == 0x07 && codes[2] == 0x01);

  const std::vector<uint8_t> rejected = {0x03, 0x02, 0x00, 0x02};
  assembler.clear();
  assembler.push(rejected.data(), rejected.size());
  CHECK(assembler.next(&frame, &len) && decode_ack(frame, len, &a) && a.id == 0x02 && !a.accepted);
}

static void test_commands() {
  CHECK(equals(build_get_version(), {0x02, 0x01, 0x01}));
  CHECK(equals(build_get_config(), {0x02, 0x05, 0x05}));
  CHECK(equals(build_get_values(), {0x02, 0x06, 0x06}));
  CHECK(equals(build_set_output_voltage(151.2f), {0x06, 0x07, 0x33, 0x33, 0x17, 0x43, 0xC7}));
  CHECK(equals(build_set_output(true), {0x06, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x0C}));
  CHECK(equals(build_set_output(false), {0x06, 0x0C, 0x01, 0x00, 0x00, 0x00, 0x0D}));
  CHECK(equals(build_clear_counters(), {0x06, 0x13, 0x00, 0x00, 0x00, 0x00, 0x13}));
  CHECK(equals(build_set_auto_stop(true), {0x06, 0x14, 0x01, 0x00, 0x00, 0x00, 0x15}));
  CHECK(equals(build_set_shutdown_current(0.5f), {0x06, 0x15, 0x00, 0x00, 0x00, 0x3F, 0x54}));

  // MD5 of the empty string: the "no password" login.
  const Command login = build_check_password("D41D8CD98F00B204E9800998ECF8427E");
  CHECK(login.len == 36 && login.data[0] == 0x23 && login.data[1] == 0x02 && login.data[34] == 0x00);
  uint8_t sum = 0;
  for (size_t i = 1; i < 35; i++)
    sum += login.data[i];
  CHECK(login.data[35] == sum);
  CHECK(build_check_password("short").len == 0);
}

int main() {
  test_values();
  test_config();
  test_assembler();
  test_commands();
  if (failures == 0)
    std::printf("hw_charger: all tests passed\n");
  return failures == 0 ? 0 : 1;
}

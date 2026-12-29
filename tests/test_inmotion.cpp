// Host tests for the Inmotion V2 protocol code. Run with tests/run.sh.
//
// The real-time and car type frames come from third-party captures of a V11 quoted in
// docs/protocols/inmotion-v2.md; request frames are compared with the ones listed there.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../components/euc_inmotion/protocol.h"

using namespace esphome::euc_inmotion;

static int failures = 0;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
      failures++; \
    } \
  } while (0)

static bool near(float a, float b) { return std::fabs(a - b) < 0.005f; }

static const std::vector<uint8_t> REAL_TIME = {
    0xAA, 0xAA, 0x14, 0x45, 0x84, 0x63, 0x1C, 0xF6, 0xFF, 0x00, 0x00, 0x53, 0x00, 0x4E, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x51, 0x00, 0x6A, 0xFD, 0x4F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x23, 0x10, 0x2F, 0x0E, 0xFD,
    0x07, 0x52, 0x14, 0x64, 0x19, 0x00, 0x00, 0x00, 0x00, 0xCE, 0xB0, 0x00, 0xCE, 0xD5, 0xD3, 0x00, 0x00, 0x28, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x49, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x27};
static const std::vector<uint8_t> CAR_TYPE = {0xAA, 0xAA, 0x11, 0x08, 0x82, 0x01, 0x02,
                                              0x06, 0x01, 0x02, 0x01, 0x00, 0x9C};

static const Version NEW_FIRMWARE = {1, 4, 0};
static const Version OLD_FIRMWARE = {1, 3, 2};

// Feeds a whole stream and returns the number of frames; the last one stays in `frame`.
static int feed(FrameAssembler &assembler, const std::vector<uint8_t> &stream, Frame *frame) {
  int count = 0;
  Frame current;
  for (uint8_t byte : stream) {
    if (assembler.feed(byte, &current)) {
      *frame = current;
      count++;
    }
  }
  return count;
}

// Wraps a body (flags, len, cmd, data) into a wire frame: preamble, escaping, checksum.
static std::vector<uint8_t> wire(std::vector<uint8_t> body) {
  uint8_t check = 0;
  for (uint8_t byte : body)
    check ^= byte;
  body.push_back(check);
  std::vector<uint8_t> out = {0xAA, 0xAA};
  for (uint8_t byte : body) {
    if (byte == 0xAA || byte == 0xA5)
      out.push_back(0xA5);
    out.push_back(byte);
  }
  return out;
}

static bool equals(const Command &cmd, std::initializer_list<uint8_t> expected) {
  return cmd.len == expected.size() && std::memcmp(cmd.data.data(), expected.begin(), cmd.len) == 0;
}

static void test_real_time() {
  FrameAssembler assembler;
  Frame frame{};
  CHECK(feed(assembler, REAL_TIME, &frame) == 1);
  RealTime r{};
  CHECK(decode_real_time(frame, NEW_FIRMWARE, &r));
  CHECK(near(r.voltage, 72.67f));
  CHECK(near(r.current, -0.10f));
  CHECK(near(r.speed, 0.0f));
  CHECK(near(r.power, 0.0f));
  CHECK(near(r.battery, 41.31f));
  CHECK(near(r.mosfet_temperature, 30.0f));
  CHECK(near(r.board_temperature, 30.0f));
  CHECK(!r.charging);
  // The version and the data length must agree; a rejected frame stores nothing.
  RealTime untouched{};
  CHECK(!decode_real_time(frame, OLD_FIRMWARE, &untouched));
  CHECK(untouched.voltage == 0.0f && untouched.current == 0.0f);
  float distance;
  CHECK(!decode_total_distance(frame, &distance));
}

static void test_old_layout() {
  std::vector<uint8_t> body(3 + 50, 0);
  body[0] = 0x14;
  body[1] = 51;
  body[2] = 0x84;
  uint8_t *d = body.data() + 3;
  d[0] = 0xAA;  // 78.50 V: exercises escaping
  d[1] = 0x1E;
  d[8] = 0x2C;  // 300 W
  d[9] = 0x01;
  d[16] = 0x80 | 77;
  d[17] = 0xCE;
  d[20] = 0x00;
  d[38] = 0x81;
  FrameAssembler assembler;
  Frame frame{};
  CHECK(feed(assembler, wire(body), &frame) == 1);
  RealTime r{};
  CHECK(decode_real_time(frame, OLD_FIRMWARE, &r));
  CHECK(near(r.voltage, 78.50f));
  CHECK(near(r.power, 300.0f));
  CHECK(near(r.battery, 77.0f));
  CHECK(near(r.mosfet_temperature, 30.0f));
  CHECK(std::isnan(r.board_temperature));
  CHECK(r.charging);
  CHECK(!decode_real_time(frame, NEW_FIRMWARE, &r));
}

static void test_identification() {
  FrameAssembler assembler;
  Frame frame{};
  CHECK(feed(assembler, CAR_TYPE, &frame) == 1);
  CarType car{};
  CHECK(decode_car_type(frame, &car));
  CHECK(car.series == 6 && car.type == 1 && car.is_v11());
  Version version{};
  CHECK(!decode_main_version(frame, &version));

  // Three records: driver board 4.3.0, main board 1.4.0, BLE module 1.1.13.
  const std::vector<uint8_t> versions = {0x11, 29,   0x82, 0x06, 0x22, 0x00, 0x00, 0x03, 0x04, 0x00, 0x00,
                                         0x00, 0x00, 0x21, 0x00, 0x00, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00,
                                         0x23, 0x0D, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00};
  CHECK(feed(assembler, wire(versions), &frame) == 1);
  CHECK(decode_main_version(frame, &version));
  CHECK(version.major == 1 && version.minor == 4 && version.patch == 0 && version.is_new_layout());
  CHECK(!OLD_FIRMWARE.is_new_layout());
  CHECK((Version{2, 0, 0}).is_new_layout());
}

static void test_total_distance() {
  std::vector<uint8_t> body(3 + 24, 0);
  body[0] = 0x14;
  body[1] = 25;
  body[2] = 0x91;
  body[3] = 0x40;  // 123456 -> 1234.56 km
  body[4] = 0xE2;
  body[5] = 0x01;
  FrameAssembler assembler;
  Frame frame{};
  CHECK(feed(assembler, wire(body), &frame) == 1);
  float distance = 0;
  CHECK(decode_total_distance(frame, &distance) && near(distance, 1234.56f));
}

static void test_assembler() {
  FrameAssembler assembler;
  Frame frame{};
  // Noise, a frame cut short by a new preamble, then two good frames.
  std::vector<uint8_t> stream = {0x01, 0xAA, 0x02, 0xAA, 0xAA, 0x14, 0x45, 0x84};
  stream.insert(stream.end(), CAR_TYPE.begin(), CAR_TYPE.end());
  stream.insert(stream.end(), REAL_TIME.begin(), REAL_TIME.end());
  CHECK(feed(assembler, stream, &frame) == 2);

  // A5 A5 A5 AA is two bytes: A5 and AA.
  const std::vector<uint8_t> body = {0x14, 0x03, 0x84, 0xA5, 0xAA};
  CHECK(feed(assembler, wire(body), &frame) == 1);
  CHECK(frame.data_size() == 2 && frame.data()[0] == 0xA5 && frame.data()[1] == 0xAA);

  auto broken = REAL_TIME;
  broken[20] ^= 0x01;
  CHECK(feed(assembler, broken, &frame) == 0);
}

static void test_commands() {
  CHECK(equals(build_get_car_type(), {0xAA, 0xAA, 0x11, 0x02, 0x02, 0x01, 0x10}));
  CHECK(equals(build_get_versions(), {0xAA, 0xAA, 0x11, 0x02, 0x02, 0x06, 0x17}));
  CHECK(equals(build_get_real_time(), {0xAA, 0xAA, 0x14, 0x01, 0x04, 0x11}));
  CHECK(equals(build_get_total_statistics(), {0xAA, 0xAA, 0x14, 0x01, 0x11, 0x04}));
  CHECK(equals(build_headlight(true, NEW_FIRMWARE), {0xAA, 0xAA, 0x14, 0x03, 0x60, 0x50, 0x01, 0x26}));
  CHECK(equals(build_headlight(false, NEW_FIRMWARE), {0xAA, 0xAA, 0x14, 0x03, 0x60, 0x50, 0x00, 0x27}));
  CHECK(equals(build_headlight(true, OLD_FIRMWARE), {0xAA, 0xAA, 0x14, 0x03, 0x60, 0x40, 0x01, 0x36}));
  CHECK(equals(build_beep(NEW_FIRMWARE), {0xAA, 0xAA, 0x14, 0x04, 0x60, 0x51, 0x18, 0x01, 0x38}));
  CHECK(equals(build_beep(OLD_FIRMWARE), {0xAA, 0xAA, 0x14, 0x04, 0x60, 0x41, 0x18, 0x01, 0x28}));
}

int main() {
  test_real_time();
  test_old_layout();
  test_identification();
  test_total_distance();
  test_assembler();
  test_commands();
  if (failures == 0)
    std::printf("inmotion: all tests passed\n");
  return failures == 0 ? 0 : 1;
}

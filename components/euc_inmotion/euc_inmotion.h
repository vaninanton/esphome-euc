#pragma once

#ifdef USE_ESP32

#include <array>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"

#include "protocol.h"

namespace esphome::euc_inmotion {

// Entity slots. The order is the contract with the registry in __init__.py.
enum SensorSlot : uint8_t {
  SENSOR_VOLTAGE,
  SENSOR_CURRENT,
  SENSOR_BATTERY,
  SENSOR_SPEED,
  SENSOR_POWER,
  SENSOR_TOTAL_DISTANCE,
  SENSOR_MOSFET_TEMPERATURE,
  SENSOR_BOARD_TEMPERATURE,
  SENSOR_COUNT,
};

enum BinarySensorSlot : uint8_t {
  BINARY_SENSOR_CONNECTED,
  BINARY_SENSOR_CHARGING,
  BINARY_SENSOR_COUNT,
};

enum TextSensorSlot : uint8_t {
  TEXT_SENSOR_FIRMWARE_VERSION,
  TEXT_SENSOR_COUNT,
};

class EucInmotion : public ble_client::BLEClientNode, public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void dump_config() override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_sensor(SensorSlot slot, sensor::Sensor *sensor) { this->sensors_[slot] = sensor; }
  void set_binary_sensor(BinarySensorSlot slot, binary_sensor::BinarySensor *sensor) {
    this->binary_sensors_[slot] = sensor;
  }
  void set_text_sensor(TextSensorSlot slot, text_sensor::TextSensor *sensor) { this->text_sensors_[slot] = sensor; }

  // Commands. Each returns false when it was not sent.
  bool set_headlight(bool on);
  bool beep();

 protected:
  enum class Stage : uint8_t { CAR_TYPE, VERSIONS, POLLING, UNSUPPORTED };

  void handle_frame_(const Frame &frame);
  void reset_();
  bool live_() const;
  void send_next_();
  bool send_(const Command &command);
  void publish_(SensorSlot slot, float value);

  std::array<sensor::Sensor *, SENSOR_COUNT> sensors_{};
  std::array<float, SENSOR_COUNT> published_{};
  std::array<bool, SENSOR_COUNT> has_published_{};
  std::array<binary_sensor::BinarySensor *, BINARY_SENSOR_COUNT> binary_sensors_{};
  std::array<text_sensor::TextSensor *, TEXT_SENSOR_COUNT> text_sensors_{};

  FrameAssembler assembler_;
  RealTime real_time_{};
  Version version_{};
  float total_distance_{NAN};
  uint32_t last_real_time_ms_{0};
  uint32_t request_sent_ms_{0};
  uint32_t statistics_read_ms_{0};
  uint16_t notify_handle_{0};
  uint16_t write_handle_{0};
  Stage stage_{Stage::CAR_TYPE};
  bool awaiting_{false};
  bool has_real_time_{false};
  bool has_statistics_{false};
  bool statistics_requested_{false};
};

}  // namespace esphome::euc_inmotion

#endif  // USE_ESP32

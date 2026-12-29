#pragma once

#ifdef USE_ESP32

#include <array>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/number/number.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"

#include "protocol.h"

namespace esphome::hw_charger {

// Entity slots. The order is the contract with the registry in __init__.py.
enum SensorSlot : uint8_t {
  SENSOR_OUTPUT_VOLTAGE,
  SENSOR_OUTPUT_CURRENT,
  SENSOR_OUTPUT_POWER,
  SENSOR_INPUT_VOLTAGE,
  SENSOR_INPUT_CURRENT,
  SENSOR_INPUT_POWER,
  SENSOR_TEMPERATURE,
  SENSOR_TEMPERATURE_2,
  SENSOR_EFFICIENCY,
  SENSOR_CHARGED_CAPACITY,
  SENSOR_CHARGED_ENERGY,
  SENSOR_COUNT,
};

class HwCharger : public ble_client::BLEClientNode, public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void dump_config() override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_password_hash(const char *md5_hex) { this->password_hash_ = md5_hex; }
  void set_limits(float max_voltage, float max_current) {
    this->max_voltage_ = max_voltage;
    this->max_current_ = max_current;
  }
  void set_sensor(SensorSlot slot, sensor::Sensor *sensor) { this->sensors_[slot] = sensor; }
  void set_connected_binary_sensor(binary_sensor::BinarySensor *sensor) { this->connected_ = sensor; }
  void set_firmware_version_text_sensor(text_sensor::TextSensor *sensor) { this->firmware_version_ = sensor; }
  void set_hardware_version_text_sensor(text_sensor::TextSensor *sensor) { this->hardware_version_ = sensor; }
  void set_output_switch(switch_::Switch *sw) { this->output_switch_ = sw; }
  void set_auto_stop_switch(switch_::Switch *sw) { this->auto_stop_switch_ = sw; }
  void set_voltage_number(number::Number *number) { this->voltage_number_ = number; }
  void set_current_number(number::Number *number) { this->current_number_ = number; }
  void set_shutdown_current_number(number::Number *number) { this->shutdown_current_number_ = number; }

  // Commands. A write is queued and sent on the next free slot; false means it was refused.
  bool set_output(bool on);
  bool set_auto_stop(bool enabled);
  bool set_voltage(float volts);
  bool set_current(float amperes);
  bool set_shutdown_current(float amperes);
  bool clear_counters();

 protected:
  // Pending writes, one slot per setting: a newer value replaces an unsent older one.
  enum Write : uint8_t { WRITE_OUTPUT, WRITE_AUTO_STOP, WRITE_VOLTAGE, WRITE_CURRENT, WRITE_SHUTDOWN_CURRENT, WRITE_CLEAR, WRITE_COUNT };

  void handle_frame_(const uint8_t *frame, size_t len);
  void reset_();
  bool live_() const;
  bool ready_for_write_(const char *what);
  void poll_();
  void send_next_();
  void send_(const Command &command, uint8_t expected);
  void publish_(SensorSlot slot, float value);
  void publish_values_();
  void publish_config_();

  std::array<sensor::Sensor *, SENSOR_COUNT> sensors_{};
  std::array<float, SENSOR_COUNT> published_{};
  std::array<bool, SENSOR_COUNT> has_published_{};
  binary_sensor::BinarySensor *connected_{nullptr};
  text_sensor::TextSensor *firmware_version_{nullptr};
  text_sensor::TextSensor *hardware_version_{nullptr};
  switch_::Switch *output_switch_{nullptr};
  switch_::Switch *auto_stop_switch_{nullptr};
  number::Number *voltage_number_{nullptr};
  number::Number *current_number_{nullptr};
  number::Number *shutdown_current_number_{nullptr};

  FrameAssembler assembler_;
  Values values_{};
  Config config_{};
  std::array<float, WRITE_COUNT> write_value_{};
  std::array<bool, WRITE_COUNT> write_pending_{};
  const char *password_hash_{nullptr};
  float max_voltage_{0};
  float max_current_{0};
  uint32_t last_response_ms_{0};
  uint32_t request_sent_ms_{0};
  uint32_t config_read_ms_{0};
  uint16_t notify_handle_{0};
  uint16_t write_handle_{0};
  uint8_t awaiting_{0};  // code of the outstanding request; 0 = none
  bool logged_in_{false};
  bool locked_{false};   // the charger rejected the password and ignores this session
  bool has_version_{false};
  bool hardware_version_asked_{false};  // asked once: not every firmware answers
  bool has_values_{false};
  bool has_config_{false};
  bool config_stale_{true};
  bool output_stale_{false};  // the values held predate an output switch write
};

}  // namespace esphome::hw_charger

#endif  // USE_ESP32

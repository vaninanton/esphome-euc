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
#include "esphome/core/defines.h"
#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

#include "protocol.h"

namespace esphome::euc_leaperkim {

// Entity slots. The order is the contract with the registry in __init__.py.
enum SensorSlot : uint8_t {
  SENSOR_VOLTAGE,
  SENSOR_BATTERY,
  SENSOR_SPEED,
  SENSOR_TRIP_DISTANCE,
  SENSOR_TOTAL_DISTANCE,
  SENSOR_PHASE_CURRENT,
  SENSOR_PWM,
  SENSOR_POWER,
  SENSOR_LEFT_PACK_CURRENT,
  SENSOR_RIGHT_PACK_CURRENT,
  SENSOR_TEMPERATURE,
  SENSOR_CONTROLLER_TEMPERATURE,
  SENSOR_LEFT_PACK_TEMPERATURE,
  SENSOR_RIGHT_PACK_TEMPERATURE,
  SENSOR_CELL_VOLTAGE_MIN,
  SENSOR_CELL_VOLTAGE_MAX,
  SENSOR_CELL_VOLTAGE_DELTA,
  SENSOR_AUTO_OFF,
  SENSOR_COUNT,
};

enum BinarySensorSlot : uint8_t {
  BINARY_SENSOR_CONNECTED,
  BINARY_SENSOR_CHARGING,
  BINARY_SENSOR_COUNT,
};

enum TextSensorSlot : uint8_t {
  TEXT_SENSOR_MODEL,
  TEXT_SENSOR_FIRMWARE_VERSION,
  TEXT_SENSOR_COUNT,
};

class EucLeaperkim : public ble_client::BLEClientNode, public PollingComponent {
 public:
  void update() override;
  void dump_config() override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_sensor(SensorSlot slot, sensor::Sensor *sensor) { this->sensors_[slot] = sensor; }
  void set_binary_sensor(BinarySensorSlot slot, binary_sensor::BinarySensor *sensor) {
    this->binary_sensors_[slot] = sensor;
  }
  void set_text_sensor(TextSensorSlot slot, text_sensor::TextSensor *sensor) { this->text_sensors_[slot] = sensor; }
  void set_headlight_switch(switch_::Switch *sw) { this->headlight_switch_ = sw; }
  void set_max_charge_voltage_number(number::Number *number) { this->max_charge_voltage_number_ = number; }

  // Commands. Each returns false when it was not sent.
  bool set_headlight(bool on);
  bool set_max_charge_voltage(float volts);
  bool reset_trip();
  bool beep();
  bool chant();
#ifdef USE_TIME
  void set_time(time::RealTimeClock *time) { this->time_ = time; }
#endif

 protected:
  static constexpr uint8_t MAX_CELLS = 48;
  static constexpr uint16_t FIRST_LDAP_MODEL = 5;  // Lynx; older models get the LkAp frame as well

  struct Pack {
    std::array<uint16_t, MAX_CELLS> millivolts{};
    uint8_t cells{0};          // reported by the wheel; 0 until known
    float temperature{NAN};    // hottest sensor
    float current{NAN};
  };

  void handle_frame_(const uint8_t *frame, size_t len);
  void reset_();
  bool live_() const;
  bool send_(const Command &command);
  void chant_step_(size_t tone);
  void sync_time_();
  bool legacy_pair_() const { return this->common_.model_id < FIRST_LDAP_MODEL; }
  void publish_(SensorSlot slot, float value);
  void publish_(BinarySensorSlot slot, bool value);
  void publish_(TextSensorSlot slot, const char *value);
  void publish_cells_(uint8_t model_cells);

  std::array<sensor::Sensor *, SENSOR_COUNT> sensors_{};
  std::array<float, SENSOR_COUNT> published_{};
  std::array<bool, SENSOR_COUNT> has_published_{};
  std::array<binary_sensor::BinarySensor *, BINARY_SENSOR_COUNT> binary_sensors_{};
  std::array<text_sensor::TextSensor *, TEXT_SENSOR_COUNT> text_sensors_{};
  switch_::Switch *headlight_switch_{nullptr};
  number::Number *max_charge_voltage_number_{nullptr};

  FrameAssembler assembler_;
  Common common_{};
  Live live_page_{};
  Settings settings_{};
  std::array<Pack, 2> packs_{};
  const Model *model_{nullptr};
  float wheel_soc_{NAN};  // percent computed by the wheel, when it reports one
  uint32_t last_frame_ms_{0};
  uint32_t published_version_{0};
  uint16_t char_handle_{0};
  bool has_common_{false};
  bool has_live_page_{false};
  bool has_settings_{false};
  bool headlight_stale_{false};  // the settings held predate a headlight command
  bool has_model_{false};
#ifdef USE_TIME
  time::RealTimeClock *time_{nullptr};
  bool time_synced_{false};  // once per connection
#endif
};

}  // namespace esphome::euc_leaperkim

#endif  // USE_ESP32

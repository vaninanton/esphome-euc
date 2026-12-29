#pragma once

#ifdef USE_ESP32

#include <vector>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::fodsports_fx7 {

/// One headset: its entities and what is known about it.
class Fx7Headset {
 public:
  explicit Fx7Headset(uint64_t address) : address(address) {}
  void set_battery_sensor(sensor::Sensor *sensor) { this->battery = sensor; }
  void set_rssi_sensor(sensor::Sensor *sensor) { this->rssi = sensor; }
  void set_present_binary_sensor(binary_sensor::BinarySensor *sensor) { this->present = sensor; }

  uint64_t address;
  sensor::Sensor *battery{nullptr};
  sensor::Sensor *rssi{nullptr};
  binary_sensor::BinarySensor *present{nullptr};
  // millis() timestamps; each is valid only while its flag is set.
  uint32_t last_seen_ms{0};
  uint32_t last_read_ms{0};
  uint32_t last_attempt_ms{0};
  uint32_t last_rssi_ms{0};
  bool seen{false};
  bool read{false};
  bool attempted{false};
  bool rssi_published{false};
};

/// Reads the battery level of several headsets through one BLE client, one headset at a time.
///
/// A headset drops an unpaired link after about 11 s and refuses to pair, so there is nothing to
/// hold a connection for: the hub connects when a headset is on the air, waits for the Battery
/// Service value and disconnects. See docs/protocols/fodsports-fx7.md.
class FodsportsFx7 : public ble_client::BLEClientNode,
                     public esp32_ble_tracker::ESPBTDeviceListener,
                     public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void dump_config() override;
  bool parse_device(const esp32_ble_tracker::ESPBTDevice &device) override;
  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void add_headset(Fx7Headset *headset) { this->headsets_.push_back(headset); }

 protected:
  // Both base classes have a parent_; this is the BLE client.
  ble_client::BLEClient *client_() { return this->ble_client::BLEClientNode::parent_; }
  void start_(Fx7Headset *headset);
  void release_();
  void on_battery_(const uint8_t *value, uint16_t len);
  void publish_presence_(Fx7Headset *headset, uint32_t now);

  std::vector<Fx7Headset *> headsets_;
  Fx7Headset *active_{nullptr};  // the headset that holds the client
  uint16_t char_handle_{0};
  bool done_{false};             // the active headset has delivered its value
};

}  // namespace esphome::fodsports_fx7

#endif  // USE_ESP32

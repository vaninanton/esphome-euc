#include "fodsports_fx7.h"

#ifdef USE_ESP32

#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::fodsports_fx7 {

static const char *const TAG = "fodsports_fx7";

static constexpr uint16_t BATTERY_SERVICE_UUID = 0x180F;
static constexpr uint16_t BATTERY_LEVEL_UUID = 0x2A19;
static constexpr uint32_t POLL_INTERVAL_MS = 5 * 60 * 1000;  // per headset
static constexpr uint32_t ATTEMPT_TIMEOUT_MS = 45 * 1000;
static constexpr uint32_t RETRY_AFTER_MS = 60 * 1000;        // counted from the start of the attempt
static constexpr uint32_t HEARD_WITHIN_MS = 60 * 1000;       // only connect to a headset that is on the air
static constexpr uint32_t PRESENCE_TIMEOUT_MS = 10 * 60 * 1000;
static constexpr uint32_t RSSI_INTERVAL_MS = 30 * 1000;

void FodsportsFx7::setup() {
  // The client belongs to nobody until a headset is due.
  this->client_()->set_enabled(false);
}

void FodsportsFx7::dump_config() {
  ESP_LOGCONFIG(TAG, "Fodsports FX7: %u headset(s)", static_cast<unsigned>(this->headsets_.size()));
}

bool FodsportsFx7::parse_device(const esp32_ble_tracker::ESPBTDevice &device) {
  const uint64_t address = device.address_uint64();
  for (auto *headset : this->headsets_) {
    if (headset->address != address)
      continue;
    const uint32_t now = millis();
    headset->seen = true;
    headset->last_seen_ms = now;
    if (headset->rssi != nullptr && (!headset->rssi_published || now - headset->last_rssi_ms >= RSSI_INTERVAL_MS)) {
      headset->rssi_published = true;
      headset->last_rssi_ms = now;
      headset->rssi->publish_state(device.get_rssi());
    }
    break;
  }
  return false;  // other listeners and the client itself still need this advertisement
}

void FodsportsFx7::start_(Fx7Headset *headset) {
  this->active_ = headset;
  this->done_ = false;
  headset->attempted = true;
  headset->last_attempt_ms = millis();
  this->client_()->set_address(headset->address);
  this->client_()->set_enabled(true);
}

void FodsportsFx7::release_() {
  this->client_()->set_enabled(false);
  this->active_ = nullptr;
  this->done_ = false;
}

void FodsportsFx7::update() {
  const uint32_t now = millis();
  for (auto *headset : this->headsets_)
    this->publish_presence_(headset, now);

  if (this->active_ != nullptr) {
    if (this->done_) {
      this->release_();
    } else if (now - this->active_->last_attempt_ms >= ATTEMPT_TIMEOUT_MS) {
      ESP_LOGD(TAG, "No battery level within the attempt window");
      this->release_();
    }
    return;
  }
  // The address may only change while the client is idle.
  if (this->client_()->state() != esp32_ble_tracker::ClientState::IDLE)
    return;
  // Among the headsets that are due, the one that has waited longest since its last attempt goes
  // first, so that headsets which keep failing cannot starve the others.
  Fx7Headset *next = nullptr;
  uint32_t longest = 0;
  for (auto *headset : this->headsets_) {
    if (!headset->seen || now - headset->last_seen_ms >= HEARD_WITHIN_MS)
      continue;
    if (headset->read && now - headset->last_read_ms < POLL_INTERVAL_MS)
      continue;
    if (headset->attempted && now - headset->last_attempt_ms < RETRY_AFTER_MS)
      continue;
    const uint32_t waited = headset->attempted ? now - headset->last_attempt_ms : UINT32_MAX;
    if (next == nullptr || waited > longest) {
      next = headset;
      longest = waited;
    }
  }
  if (next != nullptr)
    this->start_(next);
}

void FodsportsFx7::publish_presence_(Fx7Headset *headset, uint32_t now) {
  // Forgotten once expired: millis() wraps around, and an old timestamp would look recent again.
  if (headset->seen && now - headset->last_seen_ms >= PRESENCE_TIMEOUT_MS)
    headset->seen = false;
  const bool present = headset->seen;
  if (headset->present != nullptr && (!headset->present->has_state() || headset->present->state != present))
    headset->present->publish_state(present);
  if (present)
    return;
  // Advertising has long gaps, so presence is approximate; an absent headset has no known values.
  if (headset->battery != nullptr && (!headset->battery->has_state() || !std::isnan(headset->battery->state)))
    headset->battery->publish_state(NAN);
  if (headset->rssi != nullptr && headset->rssi_published) {
    headset->rssi_published = false;
    headset->rssi->publish_state(NAN);
  }
}

void FodsportsFx7::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                       esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      this->char_handle_ = 0;
      this->node_state = esp32_ble_tracker::ClientState::IDLE;
      break;
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *chr = this->client_()->get_characteristic(BATTERY_SERVICE_UUID, BATTERY_LEVEL_UUID);
      if (chr == nullptr) {
        ESP_LOGW(TAG, "Battery Service not found");
        break;
      }
      this->char_handle_ = chr->handle;
      // The value arrives as a notification; the read covers a headset that does not send one.
      const esp_err_t err = this->client_()->register_for_notify(this->char_handle_);
      if (err != ESP_OK)
        ESP_LOGW(TAG, "Subscribing to notifications failed: %d", err);
      esp_ble_gattc_read_char(this->client_()->get_gattc_if(), this->client_()->get_conn_id(), this->char_handle_,
                              ESP_GATT_AUTH_REQ_NONE);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle == this->char_handle_)
        this->node_state = esp32_ble_tracker::ClientState::ESTABLISHED;
      break;
    case ESP_GATTC_NOTIFY_EVT:
      if (param->notify.handle == this->char_handle_)
        this->on_battery_(param->notify.value, param->notify.value_len);
      break;
    case ESP_GATTC_READ_CHAR_EVT:
      if (param->read.handle == this->char_handle_ && param->read.status == ESP_GATT_OK)
        this->on_battery_(param->read.value, param->read.value_len);
      break;
    default:
      break;
  }
}

void FodsportsFx7::on_battery_(const uint8_t *value, uint16_t len) {
  if (this->active_ == nullptr || len < 1 || value[0] > 100)
    return;
  const uint32_t now = millis();
  Fx7Headset *headset = this->active_;
  headset->read = true;
  headset->last_read_ms = now;
  headset->seen = true;
  headset->last_seen_ms = now;
  if (headset->battery != nullptr && (!headset->battery->has_state() || headset->battery->state != value[0]))
    headset->battery->publish_state(value[0]);
  this->done_ = true;  // update() releases the client, outside of the Bluetooth callback
}

}  // namespace esphome::fodsports_fx7

#endif  // USE_ESP32

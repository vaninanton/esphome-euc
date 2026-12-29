#include "euc_inmotion.h"

#ifdef USE_ESP32

#include <cmath>
#include <cstdio>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::euc_inmotion {

static const char *const TAG = "euc_inmotion";

// Nordic UART service.
static const auto SERVICE_UUID = esp32_ble_tracker::ESPBTUUID::from_raw("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
static const auto WRITE_UUID = esp32_ble_tracker::ESPBTUUID::from_raw("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
static const auto NOTIFY_UUID = esp32_ble_tracker::ESPBTUUID::from_raw("6e400003-b5a3-f393-e0a9-e50e24dcca9e");
static constexpr uint32_t POLL_PERIOD_MS = 1000;
static constexpr uint32_t STALE_AFTER_MS = 5000;
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 2000;
static constexpr uint32_t STATISTICS_INTERVAL_MS = 30000;

void EucInmotion::setup() {
  // Polling runs on its own clock: the update interval only paces publishing, and a slow one must
  // not let the last frame go stale.
  this->set_interval(POLL_PERIOD_MS, [this]() { this->send_next_(); });
}

void EucInmotion::dump_config() {
  ESP_LOGCONFIG(TAG, "Inmotion V11 wheel");
  LOG_UPDATE_INTERVAL(this);
}

void EucInmotion::reset_() {
  this->assembler_.clear();
  this->notify_handle_ = 0;
  this->write_handle_ = 0;
  this->stage_ = Stage::CAR_TYPE;
  this->awaiting_ = false;
  this->has_real_time_ = false;
  this->has_statistics_ = false;
  this->statistics_requested_ = false;
}

bool EucInmotion::live_() const {
  return this->node_state == esp32_ble_tracker::ClientState::ESTABLISHED && this->has_real_time_ &&
         millis() - this->last_real_time_ms_ < STALE_AFTER_MS;
}

void EucInmotion::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                      esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      this->reset_();
      this->node_state = esp32_ble_tracker::ClientState::IDLE;
      this->update();
      break;
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *notify = this->parent_->get_characteristic(SERVICE_UUID, NOTIFY_UUID);
      auto *write = this->parent_->get_characteristic(SERVICE_UUID, WRITE_UUID);
      if (notify == nullptr || write == nullptr) {
        ESP_LOGW(TAG, "Nordic UART service not found: not an Inmotion V2 wheel");
        break;
      }
      this->notify_handle_ = notify->handle;
      this->write_handle_ = write->handle;
      const esp_err_t err = this->parent_->register_for_notify(this->notify_handle_);
      if (err != ESP_OK)
        ESP_LOGW(TAG, "Subscribing to notifications failed: %d", err);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle == this->notify_handle_)
        this->node_state = esp32_ble_tracker::ClientState::ESTABLISHED;
      break;
    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle != this->notify_handle_)
        break;
      Frame frame;
      for (uint16_t i = 0; i < param->notify.value_len; i++) {
        if (this->assembler_.feed(param->notify.value[i], &frame))
          this->handle_frame_(frame);
      }
      break;
    }
    default:
      break;
  }
}

void EucInmotion::handle_frame_(const Frame &frame) {
  this->awaiting_ = false;
  CarType car;
  if (decode_car_type(frame, &car)) {
    if (car.is_v11()) {
      this->stage_ = Stage::VERSIONS;
    } else {
      // Other models lay the same messages out differently; decoding them as a V11 would
      // publish wrong numbers.
      ESP_LOGE(TAG, "Model %u.%u is not supported: only the V11 (6.1) is", car.series, car.type);
      this->stage_ = Stage::UNSUPPORTED;
    }
  } else if (decode_main_version(frame, &this->version_)) {
    this->stage_ = Stage::POLLING;
    char text[16];
    snprintf(text, sizeof(text), "%u.%u.%u", this->version_.major, this->version_.minor, this->version_.patch);
    ESP_LOGI(TAG, "V11, main board firmware %s", text);
    auto *sensor = this->text_sensors_[TEXT_SENSOR_FIRMWARE_VERSION];
    if (sensor != nullptr)
      sensor->publish_state(text);
  } else if (this->stage_ == Stage::POLLING && decode_real_time(frame, this->version_, &this->real_time_)) {
    this->has_real_time_ = true;
    this->last_real_time_ms_ = millis();
  } else if (decode_total_distance(frame, &this->total_distance_)) {
    this->has_statistics_ = true;
    this->statistics_read_ms_ = millis();
  }
}

void EucInmotion::update() {
  const bool live = this->live_();
  auto *connected = this->binary_sensors_[BINARY_SENSOR_CONNECTED];
  if (connected != nullptr && (!connected->has_state() || connected->state != live))
    connected->publish_state(live);
  auto *charging = this->binary_sensors_[BINARY_SENSOR_CHARGING];

  if (live) {
    const RealTime &r = this->real_time_;
    this->publish_(SENSOR_VOLTAGE, r.voltage);
    this->publish_(SENSOR_CURRENT, r.current);
    this->publish_(SENSOR_BATTERY, std::round(r.battery));
    this->publish_(SENSOR_SPEED, r.speed);
    this->publish_(SENSOR_POWER, r.power);
    this->publish_(SENSOR_MOSFET_TEMPERATURE, r.mosfet_temperature);
    this->publish_(SENSOR_BOARD_TEMPERATURE, r.board_temperature);
    if (this->has_statistics_)
      this->publish_(SENSOR_TOTAL_DISTANCE, this->total_distance_);
    if (charging != nullptr && (!charging->has_state() || charging->state != r.charging))
      charging->publish_state(r.charging);
  } else {
    for (uint8_t slot = 0; slot < SENSOR_COUNT; slot++)
      this->publish_(static_cast<SensorSlot>(slot), NAN);
    if (charging != nullptr && charging->has_state())
      charging->invalidate_state();
  }
}

// The wheel only answers requests; one is outstanding at a time.
void EucInmotion::send_next_() {
  if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED || this->stage_ == Stage::UNSUPPORTED)
    return;
  if (this->awaiting_ && millis() - this->request_sent_ms_ < RESPONSE_TIMEOUT_MS)
    return;
  bool sent;
  if (this->stage_ == Stage::CAR_TYPE) {
    sent = this->send_(build_get_car_type());
  } else if (this->stage_ == Stage::VERSIONS) {
    sent = this->send_(build_get_versions());
  } else if (!this->statistics_requested_ || millis() - this->statistics_read_ms_ >= STATISTICS_INTERVAL_MS) {
    // Marked as read when asked, so an unanswered request does not starve the real-time poll.
    this->statistics_requested_ = true;
    this->statistics_read_ms_ = millis();
    sent = this->send_(build_get_total_statistics());
  } else {
    sent = this->send_(build_get_real_time());
  }
  if (sent) {
    this->awaiting_ = true;
    this->request_sent_ms_ = millis();
  }
}

bool EucInmotion::send_(const Command &command) {
  const esp_err_t err = esp_ble_gattc_write_char(
      this->parent_->get_gattc_if(), this->parent_->get_conn_id(), this->write_handle_, command.len,
      const_cast<uint8_t *>(command.data.data()), ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK)
    ESP_LOGW(TAG, "Write failed: %d", err);
  return err == ESP_OK;
}

void EucInmotion::publish_(SensorSlot slot, float value) {
  auto *sensor = this->sensors_[slot];
  if (sensor == nullptr)
    return;
  const bool same = this->published_[slot] == value || (std::isnan(this->published_[slot]) && std::isnan(value));
  if (this->has_published_[slot] && same)
    return;
  this->published_[slot] = value;
  this->has_published_[slot] = true;
  sensor->publish_state(value);
}

bool EucInmotion::set_headlight(bool on) {
  // Nothing is sent before the model and the firmware version are known.
  if (!this->live_()) {
    ESP_LOGW(TAG, "Headlight command not sent: the wheel is not connected");
    return false;
  }
  return this->send_(build_headlight(on, this->version_));
}

bool EucInmotion::beep() {
  if (!this->live_()) {
    ESP_LOGW(TAG, "Beep not sent: the wheel is not connected");
    return false;
  }
  return this->send_(build_beep(this->version_));
}

}  // namespace esphome::euc_inmotion

#endif  // USE_ESP32

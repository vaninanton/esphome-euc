#include "hw_charger.h"

#ifdef USE_ESP32

#include <algorithm>
#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::hw_charger {

static const char *const TAG = "hw_charger";

// FFE1 is the service here; FFE2 notifies and FFE3 is written.
static constexpr uint16_t SERVICE_UUID = 0xFFE1;
static constexpr uint16_t NOTIFY_UUID = 0xFFE2;
static constexpr uint16_t WRITE_UUID = 0xFFE3;
static constexpr uint32_t POLL_PERIOD_MS = 1000;
static constexpr uint32_t STALE_AFTER_MS = 5000;
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 2000;
static constexpr uint32_t CONFIG_INTERVAL_MS = 5000;  // catches changes made on the charger itself
// Auto-stop threshold; keep in step with __init__.py.
static constexpr float MIN_SHUTDOWN_CURRENT = 0.1f;
static constexpr float MAX_SHUTDOWN_CURRENT = 5.0f;
static constexpr size_t WRITE_CHUNK = 20;             // fits the default ATT MTU; split writes are accepted

void HwCharger::setup() {
  // Polling runs on its own clock: the update interval only paces publishing, and a slow one must
  // neither let the values go stale nor let the charger drop an idle link.
  this->set_interval(POLL_PERIOD_MS, [this]() { this->poll_(); });
}

void HwCharger::dump_config() {
  ESP_LOGCONFIG(TAG,
                "HW Smart Charger\n"
                "  Voltage limit: %.1f V\n"
                "  Current limit: %.1f A\n"
                "  Password: %s",
                this->max_voltage_, this->max_current_, this->password_hash_ != nullptr ? "set" : "not set");
  LOG_UPDATE_INTERVAL(this);
}

void HwCharger::reset_() {
  this->assembler_.clear();
  this->notify_handle_ = 0;
  this->write_handle_ = 0;
  this->awaiting_ = 0;
  this->logged_in_ = false;
  this->locked_ = false;
  this->has_values_ = false;
  this->has_config_ = false;
  this->config_stale_ = true;
  this->output_stale_ = false;
  this->write_pending_ = {};
}

bool HwCharger::live_() const {
  return this->node_state == esp32_ble_tracker::ClientState::ESTABLISHED && this->has_values_ &&
         millis() - this->last_response_ms_ < STALE_AFTER_MS;
}

void HwCharger::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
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
        ESP_LOGW(TAG, "Service FFE1 with characteristics FFE2 / FFE3 not found: not an HW Smart Charger");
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
      this->assembler_.push(param->notify.value, param->notify.value_len);
      const uint8_t *frame;
      size_t len;
      while (this->assembler_.next(&frame, &len))
        this->handle_frame_(frame, len);
      break;
    }
    default:
      break;
  }
}

void HwCharger::handle_frame_(const uint8_t *frame, size_t len) {
  const uint8_t code = code_of(frame);
  this->last_response_ms_ = millis();
  if (code == this->awaiting_)
    this->awaiting_ = 0;

  Ack ack;
  char version[24];
  if (decode_ack(frame, len, &ack)) {
    if (ack.id == CODE_CHECK_PASSWORD) {
      this->logged_in_ = ack.accepted;
      this->locked_ = !ack.accepted;
      if (this->locked_)
        ESP_LOGE(TAG, "The charger rejected the password; releasing it. Fix the password in the configuration.");
    } else {
      if (!ack.accepted)
        ESP_LOGW(TAG, "The charger rejected the write 0x%02X", ack.id);
      // The confirmed state comes from the next read, never from the request.
      this->config_stale_ = true;
    }
  } else if (decode_values(frame, len, &this->values_)) {
    this->has_values_ = true;
    // An answer to a request sent before the output write still carries the old state.
    if (!this->write_pending_[WRITE_OUTPUT] && this->awaiting_ != CODE_OUTPUT_SWITCH)
      this->output_stale_ = false;
  } else if (decode_config(frame, len, &this->config_)) {
    this->has_config_ = true;
    this->config_stale_ = this->write_pending_[WRITE_AUTO_STOP];
    this->config_read_ms_ = millis();
  } else if (decode_version(frame, len, CODE_HARDWARE_VERSION, version, sizeof(version))) {
    ESP_LOGI(TAG, "Board %s", version);
    if (this->hardware_version_ != nullptr)
      this->hardware_version_->publish_state(version);
  } else if (decode_version(frame, len, CODE_VERSION, version, sizeof(version))) {
    this->has_version_ = true;
    ESP_LOGI(TAG, "Firmware %s", version);
    if (this->firmware_version_ != nullptr)
      this->firmware_version_->publish_state(version);
  }
}

void HwCharger::update() {
  const bool live = this->live_();
  if (this->connected_ != nullptr && (!this->connected_->has_state() || this->connected_->state != live))
    this->connected_->publish_state(live);

  if (live) {
    this->publish_values_();
    if (this->has_config_)
      this->publish_config_();
  } else {
    for (uint8_t slot = 0; slot < SENSOR_COUNT; slot++)
      this->publish_(static_cast<SensorSlot>(slot), NAN);
    for (auto *number : {this->voltage_number_, this->current_number_, this->shutdown_current_number_}) {
      if (number != nullptr && number->has_state() && !std::isnan(number->state))
        number->publish_state(NAN);
    }
  }
}

void HwCharger::poll_() {
  if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED)
    return;
  if (this->locked_) {
    // Reconnecting would send the rejected password again. The Connect switch retries once.
    this->parent_->set_enabled(false);
    return;
  }
  if (this->awaiting_ != 0) {
    if (millis() - this->request_sent_ms_ < RESPONSE_TIMEOUT_MS)
      return;
    ESP_LOGW(TAG, "No answer to request 0x%02X", this->awaiting_);
    this->awaiting_ = 0;
    this->assembler_.clear();
  }
  this->send_next_();
}

// One request at a time; this also keeps the link alive, which the charger drops when idle.
void HwCharger::send_next_() {
  if (this->password_hash_ != nullptr && !this->logged_in_) {
    this->send_(build_check_password(this->password_hash_), CODE_CHECK_PASSWORD);
    return;
  }
  if (!this->has_version_) {
    this->send_(build_get_version(), CODE_VERSION);
    return;
  }
  if (this->hardware_version_ != nullptr && !this->hardware_version_asked_) {
    this->hardware_version_asked_ = true;
    this->send_(build_get_hardware_version(), CODE_HARDWARE_VERSION);
    return;
  }
  for (uint8_t write = 0; write < WRITE_COUNT; write++) {
    if (!this->write_pending_[write])
      continue;
    this->write_pending_[write] = false;
    const float value = this->write_value_[write];
    switch (write) {
      case WRITE_OUTPUT:
        this->send_(build_set_output(value != 0.0f), CODE_OUTPUT_SWITCH);
        break;
      case WRITE_AUTO_STOP:
        this->send_(build_set_auto_stop(value != 0.0f), CODE_AUTO_STOP);
        break;
      case WRITE_VOLTAGE:
        this->send_(build_set_output_voltage(value), CODE_OUTPUT_VOLTAGE);
        break;
      case WRITE_CURRENT:
        this->send_(build_set_output_current(value), CODE_OUTPUT_CURRENT);
        break;
      case WRITE_SHUTDOWN_CURRENT:
        this->send_(build_set_shutdown_current(value), CODE_SHUTDOWN_CURRENT);
        break;
      default:
        this->send_(build_clear_counters(), CODE_CLEAR_COUNTERS);
        break;
    }
    return;
  }
  if (this->config_stale_ || millis() - this->config_read_ms_ >= CONFIG_INTERVAL_MS) {
    this->send_(build_get_config(), CODE_CONFIG);
    return;
  }
  this->send_(build_get_values(), CODE_VALUES);
}

void HwCharger::send_(const Command &command, uint8_t expected) {
  for (size_t offset = 0; offset < command.len; offset += WRITE_CHUNK) {
    const size_t chunk = std::min(WRITE_CHUNK, command.len - offset);
    const esp_err_t err = esp_ble_gattc_write_char(
        this->parent_->get_gattc_if(), this->parent_->get_conn_id(), this->write_handle_, chunk,
        const_cast<uint8_t *>(command.data.data() + offset), ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Write failed: %d", err);
      return;
    }
  }
  this->awaiting_ = expected;
  this->request_sent_ms_ = millis();
}

void HwCharger::publish_values_() {
  const Values &v = this->values_;
  this->publish_(SENSOR_OUTPUT_VOLTAGE, v.output_voltage);
  this->publish_(SENSOR_OUTPUT_CURRENT, v.output_current);
  this->publish_(SENSOR_OUTPUT_POWER, v.output_voltage * v.output_current);
  this->publish_(SENSOR_INPUT_VOLTAGE, v.input_voltage);
  this->publish_(SENSOR_INPUT_CURRENT, v.input_current);
  this->publish_(SENSOR_INPUT_POWER, v.input_voltage * v.input_current);
  this->publish_(SENSOR_TEMPERATURE, v.temperature);
  this->publish_(SENSOR_TEMPERATURE_2, v.temperature_2);
  this->publish_(SENSOR_EFFICIENCY, v.efficiency);
  this->publish_(SENSOR_CHARGED_CAPACITY, v.charged_amp_hours);
  this->publish_(SENSOR_CHARGED_ENERGY, v.charged_watt_hours);
  // Until the state is read back after a write, the old one would make the switch bounce.
  if (this->output_switch_ != nullptr && !this->output_stale_ &&
      (!this->output_switch_->has_state() || this->output_switch_->state != v.output_on))
    this->output_switch_->publish_state(v.output_on);
}

void HwCharger::publish_config_() {
  const Config &c = this->config_;
  if (this->voltage_number_ != nullptr &&
      (!this->voltage_number_->has_state() || this->voltage_number_->state != c.output_voltage))
    this->voltage_number_->publish_state(c.output_voltage);
  if (this->current_number_ != nullptr &&
      (!this->current_number_->has_state() || this->current_number_->state != c.output_current))
    this->current_number_->publish_state(c.output_current);
  if (this->shutdown_current_number_ != nullptr &&
      (!this->shutdown_current_number_->has_state() || this->shutdown_current_number_->state != c.shutdown_current))
    this->shutdown_current_number_->publish_state(c.shutdown_current);
  if (this->auto_stop_switch_ != nullptr && !this->config_stale_ &&
      (!this->auto_stop_switch_->has_state() || this->auto_stop_switch_->state != c.auto_stop))
    this->auto_stop_switch_->publish_state(c.auto_stop);
}

void HwCharger::publish_(SensorSlot slot, float value) {
  auto *sensor = this->sensors_[slot];
  if (sensor == nullptr)
    return;
  // Compare at the precision that is shown, so float noise does not flood Home Assistant.
  const float scale = std::pow(10.0f, sensor->get_accuracy_decimals());
  const float rounded = std::round(value * scale) / scale;
  const bool same = this->published_[slot] == rounded || (std::isnan(this->published_[slot]) && std::isnan(rounded));
  if (this->has_published_[slot] && same)
    return;
  this->published_[slot] = rounded;
  this->has_published_[slot] = true;
  sensor->publish_state(rounded);
}

bool HwCharger::ready_for_write_(const char *what) {
  if (this->live_() && this->has_config_ && !this->locked_)
    return true;
  ESP_LOGW(TAG, "%s not sent: the charger is not connected", what);
  return false;
}

bool HwCharger::set_output(bool on) {
  if (!this->ready_for_write_("Output switch"))
    return false;
  this->write_value_[WRITE_OUTPUT] = on ? 1.0f : 0.0f;
  this->write_pending_[WRITE_OUTPUT] = true;
  this->output_stale_ = true;
  return true;
}

bool HwCharger::set_auto_stop(bool enabled) {
  if (!this->ready_for_write_("Auto-stop"))
    return false;
  this->write_value_[WRITE_AUTO_STOP] = enabled ? 1.0f : 0.0f;
  this->write_pending_[WRITE_AUTO_STOP] = true;
  this->config_stale_ = true;
  return true;
}

bool HwCharger::set_voltage(float volts) {
  if (!this->ready_for_write_("Voltage"))
    return false;
  // Both the limit of the battery (configuration) and the limit of this unit apply.
  const float limit = std::min(this->max_voltage_, this->config_.max_voltage);
  if (!(volts > 0.0f) || volts > limit) {
    ESP_LOGW(TAG, "Voltage %.1f V refused: the limit is %.1f V", volts, limit);
    return false;
  }
  this->write_value_[WRITE_VOLTAGE] = volts;
  this->write_pending_[WRITE_VOLTAGE] = true;
  return true;
}

bool HwCharger::set_current(float amperes) {
  if (!this->ready_for_write_("Current"))
    return false;
  const uint8_t modules = std::max<uint8_t>(this->values_.module_count, 1);
  const float limit = std::min(this->max_current_, this->config_.max_current_single * modules);
  if (!(amperes >= 0.0f) || amperes > limit) {
    ESP_LOGW(TAG, "Current %.1f A refused: the limit is %.1f A", amperes, limit);
    return false;
  }
  this->write_value_[WRITE_CURRENT] = amperes;
  this->write_pending_[WRITE_CURRENT] = true;
  return true;
}

bool HwCharger::set_shutdown_current(float amperes) {
  if (!this->ready_for_write_("Shutdown current"))
    return false;
  if (!(amperes >= MIN_SHUTDOWN_CURRENT) || amperes > MAX_SHUTDOWN_CURRENT) {
    ESP_LOGW(TAG, "Shutdown current %.1f A refused: the range is %.1f-%.1f A", amperes, MIN_SHUTDOWN_CURRENT,
             MAX_SHUTDOWN_CURRENT);
    return false;
  }
  this->write_value_[WRITE_SHUTDOWN_CURRENT] = amperes;
  this->write_pending_[WRITE_SHUTDOWN_CURRENT] = true;
  return true;
}

bool HwCharger::clear_counters() {
  if (!this->ready_for_write_("Counter reset"))
    return false;
  this->write_pending_[WRITE_CLEAR] = true;
  return true;
}

}  // namespace esphome::hw_charger

#endif  // USE_ESP32

#include "euc_leaperkim.h"

#ifdef USE_ESP32

#include <algorithm>
#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::euc_leaperkim {

static const char *const TAG = "euc_leaperkim";

static constexpr uint16_t SERVICE_UUID = 0xFFE0;
static constexpr uint16_t CHARACTERISTIC_UUID = 0xFFE1;
static constexpr uint32_t STALE_AFTER_MS = 3000;
static constexpr uint16_t AUTO_OFF_NOT_RUNNING = 900;
static constexpr size_t WRITE_CHUNK = 20;  // fits the default ATT MTU; the wheel reassembles the stream
static constexpr uint16_t CELL_MIN_MV = 1000;
static constexpr uint16_t CELL_MAX_MV = 5000;

void EucLeaperkim::dump_config() {
  ESP_LOGCONFIG(TAG, "Leaperkim / Nosfet wheel");
  LOG_UPDATE_INTERVAL(this);
}

void EucLeaperkim::reset_() {
  this->assembler_.clear();
  this->char_handle_ = 0;
  this->has_common_ = false;
  this->has_live_page_ = false;
  this->has_settings_ = false;
  this->headlight_stale_ = false;
  this->packs_ = {};
  this->wheel_soc_ = NAN;
#ifdef USE_TIME
  this->time_synced_ = false;
#endif
}

bool EucLeaperkim::live_() const {
  return this->node_state == esp32_ble_tracker::ClientState::ESTABLISHED && this->has_common_ &&
         millis() - this->last_frame_ms_ < STALE_AFTER_MS;
}

void EucLeaperkim::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                       esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_DISCONNECT_EVT:
    case ESP_GATTC_CLOSE_EVT:
      this->reset_();
      this->node_state = esp32_ble_tracker::ClientState::IDLE;
      this->update();
      break;
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *chr = this->parent_->get_characteristic(SERVICE_UUID, CHARACTERISTIC_UUID);
      if (chr == nullptr) {
        ESP_LOGW(TAG, "Service FFE0 / characteristic FFE1 not found: not a Leaperkim or Nosfet wheel");
        break;
      }
      this->char_handle_ = chr->handle;
      const esp_err_t err = this->parent_->register_for_notify(this->char_handle_);
      if (err != ESP_OK)
        ESP_LOGW(TAG, "Subscribing to notifications failed: %d", err);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.handle == this->char_handle_)
        this->node_state = esp32_ble_tracker::ClientState::ESTABLISHED;
      break;
    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle != this->char_handle_)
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

void EucLeaperkim::handle_frame_(const uint8_t *frame, size_t len) {
  if (!decode_common(frame, len, &this->common_))
    return;
  this->has_common_ = true;
  this->last_frame_ms_ = millis();
  if (!this->has_model_) {
    this->model_ = find_model(this->common_.model_id);
    this->has_model_ = true;
    ESP_LOGI(TAG, "Model id %u: %s", this->common_.model_id, this->model_ != nullptr ? this->model_->name : "unknown");
  }

  Cells cells;
  Temperatures temperatures;
  if (decode_live(frame, len, &this->live_page_)) {
    this->has_live_page_ = true;
  } else if (decode_settings(frame, len, &this->settings_)) {
    this->has_settings_ = true;
    this->headlight_stale_ = false;
  }
  if (decode_cells(frame, len, &cells)) {
    Pack &pack = this->packs_[cells.pack];
    if (cells.cells_in_pack != 0)
      pack.cells = std::min(cells.cells_in_pack, MAX_CELLS);
    if (cells.wheel_soc >= 0)
      this->wheel_soc_ = cells.wheel_soc;
    for (uint8_t i = 0; i < cells.count && cells.first + i < MAX_CELLS; i++)
      pack.millivolts[cells.first + i] = cells.millivolts[i];
  }
  if (decode_temperatures(frame, len, &temperatures)) {
    float hottest = NAN;
    for (const float celsius : temperatures.celsius)
      hottest = std::fmax(hottest, celsius);  // skips sensors that are not fitted
    this->packs_[temperatures.pack].temperature = hottest;
  }
}

void EucLeaperkim::update() {
  const bool live = this->live_();
  if (live)
    this->sync_time_();
  this->publish_(BINARY_SENSOR_CONNECTED, live);

  if (!live) {
    for (uint8_t slot = 0; slot < SENSOR_COUNT; slot++)
      this->publish_(static_cast<SensorSlot>(slot), NAN);
    auto *charging = this->binary_sensors_[BINARY_SENSOR_CHARGING];
    if (charging != nullptr && charging->has_state())
      charging->invalidate_state();
    auto *number = this->max_charge_voltage_number_;
    if (number != nullptr && number->has_state() && !std::isnan(number->state))
      number->publish_state(NAN);
    return;
  }

  const Common &c = this->common_;
  // The cell count reported by the wheel wins over the model table.
  uint8_t cells = this->packs_[0].cells != 0 ? this->packs_[0].cells : this->packs_[1].cells;
  if (cells == 0 && this->model_ != nullptr)
    cells = this->model_->cells;

  this->publish_(SENSOR_VOLTAGE, c.voltage);
  // The wheel's own figure wins; wheels that do not report one get the factory curve.
  float battery = this->wheel_soc_;
  if (std::isnan(battery) && cells != 0)
    battery = std::round(soc_from_cell_voltage(c.voltage / cells));
  this->publish_(SENSOR_BATTERY, battery);
  this->publish_(SENSOR_SPEED, c.speed);
  this->publish_(SENSOR_TRIP_DISTANCE, c.trip_distance / 1000.0f);
  this->publish_(SENSOR_TOTAL_DISTANCE, c.total_distance / 1000.0f);
  this->publish_(SENSOR_PHASE_CURRENT, c.phase_current);
  this->publish_(SENSOR_PWM, c.pwm);
  this->publish_(SENSOR_TEMPERATURE, c.temperature);
  this->publish_(SENSOR_AUTO_OFF, c.auto_off < AUTO_OFF_NOT_RUNNING ? c.auto_off : NAN);
  this->publish_(BINARY_SENSOR_CHARGING, c.charging);

  if (this->has_live_page_) {
    const Live &l = this->live_page_;
    this->publish_(SENSOR_CONTROLLER_TEMPERATURE, l.controller_temperature);
    this->publish_(SENSOR_LEFT_PACK_CURRENT, l.left_current);
    this->publish_(SENSOR_RIGHT_PACK_CURRENT, l.right_current);
    this->publish_(SENSOR_POWER, std::round(c.voltage * (l.left_current + l.right_current)));
  }
  this->publish_(SENSOR_LEFT_PACK_TEMPERATURE, this->packs_[0].temperature);
  this->publish_(SENSOR_RIGHT_PACK_TEMPERATURE, this->packs_[1].temperature);
  this->publish_cells_(std::min(cells, MAX_CELLS));

  if (this->model_ != nullptr)
    this->publish_(TEXT_SENSOR_MODEL, this->model_->name);
  if (c.version != this->published_version_) {
    char version[9];
    format_version(c.version, version);
    this->publish_(TEXT_SENSOR_FIRMWARE_VERSION, version);
    this->published_version_ = c.version;
  }

  if (this->has_settings_) {
    const Settings &s = this->settings_;
    if (this->headlight_switch_ != nullptr && s.has_headlight && !this->headlight_stale_ &&
        (!this->headlight_switch_->has_state() || this->headlight_switch_->state != s.headlight))
      this->headlight_switch_->publish_state(s.headlight);
    const uint8_t base = charge_base(s.charge_base, this->model_);
    if (this->max_charge_voltage_number_ != nullptr && base != 0 && s.charge_limit <= 120) {
      const float volts = base + s.charge_limit / 10.0f;
      if (!this->max_charge_voltage_number_->has_state() || this->max_charge_voltage_number_->state != volts)
        this->max_charge_voltage_number_->publish_state(volts);
    }
  }
}

void EucLeaperkim::publish_cells_(uint8_t model_cells) {
  uint16_t lowest = UINT16_MAX;
  uint16_t highest = 0;
  for (const Pack &pack : this->packs_) {
    // Not every page set carries the cell count; the model table stands in.
    const uint8_t count = pack.cells != 0 ? pack.cells : model_cells;
    for (uint8_t i = 0; i < count; i++) {
      const uint16_t mv = pack.millivolts[i];
      if (mv < CELL_MIN_MV || mv > CELL_MAX_MV)
        continue;  // slot not received yet, or padding
      lowest = std::min(lowest, mv);
      highest = std::max(highest, mv);
    }
  }
  if (highest == 0)
    return;
  this->publish_(SENSOR_CELL_VOLTAGE_MIN, lowest / 1000.0f);
  this->publish_(SENSOR_CELL_VOLTAGE_MAX, highest / 1000.0f);
  this->publish_(SENSOR_CELL_VOLTAGE_DELTA, (highest - lowest) / 1000.0f);
}

void EucLeaperkim::publish_(SensorSlot slot, float value) {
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

void EucLeaperkim::publish_(BinarySensorSlot slot, bool value) {
  auto *sensor = this->binary_sensors_[slot];
  if (sensor != nullptr && (!sensor->has_state() || sensor->state != value))
    sensor->publish_state(value);
}

void EucLeaperkim::publish_(TextSensorSlot slot, const char *value) {
  auto *sensor = this->text_sensors_[slot];
  if (sensor != nullptr && (!sensor->has_state() || sensor->get_state() != value))
    sensor->publish_state(value);
}

bool EucLeaperkim::send_(const Command &command) {
  // Nothing is sent before the wheel has identified itself.
  if (command.len == 0 || !this->live_() || this->char_handle_ == 0) {
    ESP_LOGW(TAG, "Command not sent: the wheel is not connected");
    return false;
  }
  for (size_t offset = 0; offset < command.len; offset += WRITE_CHUNK) {
    const size_t chunk = std::min(WRITE_CHUNK, command.len - offset);
    const esp_err_t err = esp_ble_gattc_write_char(
        this->parent_->get_gattc_if(), this->parent_->get_conn_id(), this->char_handle_, chunk,
        const_cast<uint8_t *>(command.data.data() + offset), ESP_GATT_WRITE_TYPE_NO_RSP, ESP_GATT_AUTH_REQ_NONE);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Write failed: %d", err);
      return false;
    }
  }
  return true;
}

bool EucLeaperkim::set_headlight(bool on) {
  if (!this->send_(build_headlight(on, this->legacy_pair_())))
    return false;
  // The switch follows the next settings page, not the one received before the command.
  this->headlight_stale_ = true;
  return true;
}

bool EucLeaperkim::reset_trip() { return this->send_(build_trip_reset(this->legacy_pair_())); }

bool EucLeaperkim::beep() { return this->send_(build_beep(this->legacy_pair_())); }

bool EucLeaperkim::chant() {
  if (!this->live_()) {
    ESP_LOGW(TAG, "Command not sent: the wheel is not connected");
    return false;
  }
  this->chant_step_(0);
  return true;
}

void EucLeaperkim::sync_time_() {
#ifdef USE_TIME
  if (this->time_ == nullptr || this->time_synced_)
    return;
  const ESPTime utc = this->time_->utcnow();
  if (!utc.is_valid())
    return;  // the clock of the ESP32 is not set yet; try again on the next update
  // The frame carries whole hours only. Shifting the time by the same whole hours keeps the
  // wheel's UTC clock exact in zones with a half-hour offset.
  const int8_t zone_hours = static_cast<int8_t>(ESPTime::timezone_offset() / 3600);
  const ESPTime t = ESPTime::from_epoch_utc(utc.timestamp + zone_hours * 3600);
  if (this->send_(build_time_sync(t.year, t.month, t.day_of_month, t.hour, t.minute, t.second, zone_hours))) {
    this->time_synced_ = true;
    ESP_LOGI(TAG, "Clock of the wheel set to %04u-%02u-%02u %02u:%02u:%02u UTC%+d", t.year, t.month, t.day_of_month,
             t.hour, t.minute, t.second, zone_hours);
  }
#endif
}

void EucLeaperkim::chant_step_(size_t tone) {
  // The shortest tone at the lowest volume; the rhythm is in the pauses. A failed write ends it.
  if (!this->send_(build_tone(1, 1)) || tone + 1 >= CHANT_TONES)
    return;
  // Pressing the button again restarts the rhythm: the timeout name is reused.
  this->set_timeout("chant", CHANT_GAPS_MS[tone], [this, tone]() { this->chant_step_(tone + 1); });
}

bool EucLeaperkim::set_max_charge_voltage(float volts) {
  // The limit is sent relative to a per-model base; a wrong base shifts it by 24 V.
  const uint8_t base = this->has_settings_ ? charge_base(this->settings_.charge_base, this->model_) : 0;
  if (base == 0) {
    ESP_LOGW(TAG, "Charge limit not sent: the charge voltage base of this wheel is unknown");
    return false;
  }
  // A wheel skips a value it does not accept without any reply, so the range is checked here.
  const uint8_t lowest = this->model_ != nullptr ? this->model_->charge_limit_min : 0;
  const uint8_t highest = this->model_ != nullptr ? this->model_->charge_limit_max : 120;
  const float tenths = std::round((volts - base) * 10.0f);
  if (std::isnan(tenths) || tenths < lowest || tenths > highest) {
    ESP_LOGW(TAG, "Charge limit %.1f V is outside %.1f-%.1f V", volts, base + lowest / 10.0f, base + highest / 10.0f);
    return false;
  }
  return this->send_(build_charge_limit(static_cast<uint8_t>(tenths)));
}

}  // namespace esphome::euc_leaperkim

#endif  // USE_ESP32

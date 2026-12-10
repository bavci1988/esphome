#pragma once

#include <cstddef>
#include <cstdint>

namespace esphome::tuya {

/// The sleep window of the HC32 thermostat firmware (TRV16): DP101 turns it on, DP102 holds its start and end as
/// hour, minute, hour, minute. While it is on, the MCU's clock task may change the sleep mode (sm) of its product
/// info at any minute, so a version-0 MCU's sleep request is not granted. A write or a changed report of DP101 or
/// DP102 makes the last product info stale until the MCU sent it again.
class TuyaLowPowerSleepWindow final {
 public:
  static constexpr uint8_t ENABLE_DP = 101;
  static constexpr uint8_t WINDOW_DP = 102;
  static constexpr uint8_t HEATING_SCHEDULE_DP = 107;

  /// False for a DP101, DP102 or DP107 value that the HC32 firmware reads without checking its length or range.
  static bool valid_datapoint(uint8_t id, uint8_t type, const uint8_t *value, size_t size) {
    if (id == ENABLE_DP)
      return type == BOOLEAN_TYPE && size == 1 && value[0] <= 1;
    if (id == WINDOW_DP)
      return type == RAW_TYPE && size == 4 && valid_time(value) && valid_time(value + 2);
    if (id == HEATING_SCHEDULE_DP) {
      // Eight program slots: hour, minute, temperature (16 bits)
      if (type != RAW_TYPE || size != 32)
        return false;
      for (size_t i = 0; i < 32; i += 4) {
        if (!valid_time(value + i))
          return false;
      }
    }
    return true;
  }

  /// The MCU sent its product info; the reports that follow are compared with each other only.
  void product_received() {
    this->product_current_ = true;
    this->enable_seen_ = false;
    this->window_seen_ = false;
  }
  /// The MCU restarted: its product info is needed again.
  void mcu_restarted() {
    this->product_current_ = false;
    this->enable_seen_ = false;
    this->window_seen_ = false;
  }

  /// A write of the datapoint. True when it makes the product info stale.
  bool written(uint8_t id) { return (id == ENABLE_DP || id == WINDOW_DP) && this->make_stale_(); }

  /// A report of the datapoint, already checked with valid_datapoint(). True when it makes the product info stale.
  bool reported(uint8_t id, const uint8_t *value) {
    if (id == ENABLE_DP) {
      const bool changed = this->enable_seen_ && this->enabled_ != (value[0] != 0);
      this->enabled_ = value[0] != 0;
      this->enable_seen_ = true;
      return changed && this->make_stale_();
    }
    if (id == WINDOW_DP) {
      bool changed = false;
      for (size_t i = 0; i < 4; ++i) {
        changed |= this->window_seen_ && this->window_[i] != value[i];
        this->window_[i] = value[i];
      }
      this->window_seen_ = true;
      return changed && this->make_stale_();
    }
    return false;
  }

  /// Whether the sleep mode of the last product info still holds.
  bool standby_mode_stable() const { return this->product_current_ && !(this->enable_seen_ && this->enabled_); }

 protected:
  static constexpr uint8_t RAW_TYPE = 0;
  static constexpr uint8_t BOOLEAN_TYPE = 1;

  static bool valid_time(const uint8_t *value) { return value[0] < 24 && value[1] < 60; }
  bool make_stale_() {
    const bool was_current = this->product_current_;
    this->product_current_ = false;
    return was_current;
  }

  uint8_t window_[4]{};
  bool enabled_{false};
  bool enable_seen_{false};
  bool window_seen_{false};
  bool product_current_{false};
};

}  // namespace esphome::tuya

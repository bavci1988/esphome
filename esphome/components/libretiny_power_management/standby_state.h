#pragma once

// When the next standby attempt is due, and how a wake is judged. No MCU protocol and no SDK, so it can be
// tested on the host.
#include <algorithm>
#include <cstdint>

namespace esphome::libretiny_power_management {

class StandbyState final {
 public:
  // Wake reasons, the same bits as LT_WAKE_* in LibreTiny's lt_sleep.h
  static constexpr uint32_t WAKE_TIMER = 1u << 0;
  static constexpr uint32_t WAKE_PIN = 1u << 1;
  static constexpr uint32_t WAKE_WIFI = 1u << 2;
  static constexpr uint32_t WAKE_OTHER = 1u << 31;
  // After an unexpected wake, the wait before the next attempt doubles up to this.
  static constexpr uint32_t MAX_BACKOFF_MS = 10 * 60 * 1000;
  // PM refusals in a row (e.g. a wakelock that is never released) that count as one failure.
  static constexpr uint8_t MAX_PM_REFUSALS = 3;

  void configure(uint32_t quiet_ms, uint32_t awake_ms) {
    quiet_ms_ = quiet_ms;
    awake_ms_ = awake_ms;
  }

  // A fresh boot gets the same initial awake guard as a physical resume.
  void boot(uint32_t now) {
    booted_ = true;
    last_wake_ms_ = now;
    stable_ = false;
    failures_ = 0;
  }

  // Only the application/protocol owner can request a sleep. The platform
  // never synthesizes an MCU CMD38 request, or turns an ACK into consent.
  bool due(uint32_t now, uint32_t generation, bool requested, bool all_owners_idle) {
    if (!booted_ || !requested || !all_owners_idle) {
      stable_ = false;
      return false;
    }

    if (!stable_ || observed_generation_ != generation) {
      observed_generation_ = generation;
      stable_since_ms_ = now;
      stable_ = true;
      return false;
    }

    return this->awake_hold_over(now) && static_cast<uint32_t>(now - stable_since_ms_) >= quiet_ms_;
  }

  // The minimum awake time since the last wake (with the backoff for unexpected wakes) is over.
  bool awake_hold_over(uint32_t now) const {
    return static_cast<uint32_t>(now - this->last_wake_ms_) >= this->awake_hold_ms();
  }

  // The minimum awake time, doubled for every unexpected wake in a row, up to MAX_BACKOFF_MS.
  uint32_t awake_hold_ms() const {
    uint32_t hold = awake_ms_;
    for (uint8_t i = 0; i < failures_ && hold < MAX_BACKOFF_MS; ++i)
      hold *= 2;
    return std::min(hold, MAX_BACKOFF_MS);
  }

  // Restart the quiet interval after any failed lifecycle preparation.
  void postpone() { stable_ = false; }

  // Consume one request after the chip went through PM. An unexpected wake lengthens the
  // awake hold before the next attempt; an expected one resets it.
  void finished(uint32_t now, bool expected_resume) {
    stable_ = false;
    last_wake_ms_ = now;
    pm_refusals_ = 0;
    if (expected_resume) {
      failures_ = 0;
    } else if (failures_ < UINT8_MAX) {
      ++failures_;
    }
  }

  // Consume one request that PM refused to suspend. An occasional refusal is no failure; one that
  // repeats counts as one. Returns true when it counted.
  bool pm_refused(uint32_t now) {
    if (++pm_refusals_ < MAX_PM_REFUSALS) {
      this->not_entered(now);
      return false;
    }
    this->finished(now, false);
    return true;
  }

  // Consume one request that did not reach the sleep (activity at the last moment, the wake
  // line already active, a wakelock still held). Not a failure.
  void not_entered(uint32_t now) {
    stable_ = false;
    last_wake_ms_ = now;
  }

  uint8_t failures() const { return failures_; }

  // A wake by the timer or the wake pin (or by received data, while the link stays up) is expected; a software or
  // other internal event is not.
  // refused: the SDK did not let the chip sleep. With the link kept up, the WLAN driver refuses while it still has
  // received data to deliver; with a wake pin, an active pin refuses. Nothing was lost in either case, and the next
  // attempt may succeed. Any other refusal is not expected.
  static bool expected_wake(bool refused, uint32_t reason, bool has_wake_pin, bool wifi_wake = false) {
    if (refused)
      return (wifi_wake && (reason & WAKE_WIFI) != 0) || (has_wake_pin && (reason & WAKE_PIN) != 0);
    if ((reason & WAKE_OTHER) != 0)
      return false;
    const uint32_t expected = WAKE_TIMER | (has_wake_pin ? WAKE_PIN : 0u) | (wifi_wake ? WAKE_WIFI : 0u);
    return (reason & expected) != 0;
  }

 private:
  uint32_t quiet_ms_{250};
  uint32_t awake_ms_{5000};
  uint32_t last_wake_ms_{0};
  uint32_t stable_since_ms_{0};
  uint32_t observed_generation_{0};
  uint8_t failures_{0};
  uint8_t pm_refusals_{0};
  bool booted_{false};
  bool stable_{false};
};

}  // namespace esphome::libretiny_power_management

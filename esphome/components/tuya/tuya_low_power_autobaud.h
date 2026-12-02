#pragma once

// Finds the baud rate of a low-power Tuya MCU (9600 or 115200), testable on the host without ESPHome.
// Each probe sends CMD01 at one rate; only a product info answer locks that rate.
// Any other frame keeps the current rate and asks for the product info again once the MCU pauses.
#include <cstddef>
#include <cstdint>

#include "tuya_low_power_product.h"

namespace esphome::tuya {

class TuyaLowPowerAutoBaud {
 public:
  static constexpr uint32_t PROBE_TIMEOUT_MS = 500;
  // After this many probes without any frame (the MCU sleeps or is absent) the scan slows down: a probe every
  // SLOW_PROBE_TIMEOUT_MS, and the rate changes only after SLOW_RATE_PROBES of them, since a change restarts the UART.
  static constexpr uint32_t FAST_PROBE_ATTEMPTS = 20;
  static constexpr uint32_t SLOW_PROBE_TIMEOUT_MS = 2000;
  static constexpr uint8_t SLOW_RATE_PROBES = 150;  // 5 minutes
  // Quiet time after a frame before the product query is sent again at the same rate.
  static constexpr uint32_t MIN_PROBE_GAP_MS = 100;
  // A rate change waits at most this long for a frame that is still coming in.
  static constexpr uint32_t RX_GRACE_MS = 300;
  static constexpr uint32_t BAUD_SLOW = 9600;
  static constexpr uint32_t BAUD_FAST = 115200;

  /// Turns the scan on; it runs from start().
  void enable() { this->state_ = State::STATE_ENABLED; }

  void start(uint32_t configured_baud) {
    this->candidate_ = configured_baud == BAUD_FAST ? BAUD_FAST : BAUD_SLOW;
    this->silent_probes_ = 0;
    this->rate_probes_ = 0;
    this->state_ = State::STATE_SEARCHING;
    this->waiting_ = false;
    this->rate_proven_ = false;
  }

  bool enabled() const { return this->state_ != State::STATE_OFF; }
  bool searching() const { return this->state_ == State::STATE_SEARCHING; }
  bool locked() const { return this->state_ == State::STATE_LOCKED; }
  /// The MCU has not sent a frame for FAST_PROBE_ATTEMPTS probes.
  bool slow() const { return this->silent_probes_ > FAST_PROBE_ATTEMPTS; }
  uint32_t baud() const { return this->candidate_; }

  /// Polled from the main loop; true when a probe is due at baud(), which may have changed.
  /// receiving: a frame is coming in, so a rate change waits up to RX_GRACE_MS for it.
  bool probe_due(uint32_t now, bool receiving) {
    if (this->state_ != State::STATE_SEARCHING)
      return false;
    if (!this->waiting_)
      return true;
    const uint32_t since_probe = now - this->sent_at_ms_;
    if (this->rate_proven_) {
      // Ask again at this rate once the MCU pauses, or after a full window of steady traffic.
      if (now - this->heard_at_ms_ < MIN_PROBE_GAP_MS && since_probe < PROBE_TIMEOUT_MS)
        return false;
      this->waiting_ = false;
      return true;
    }
    const uint32_t timeout = this->slow() ? SLOW_PROBE_TIMEOUT_MS : PROBE_TIMEOUT_MS;
    if (since_probe < timeout)
      return false;
    const bool change_rate = !this->slow() || this->rate_probes_ >= SLOW_RATE_PROBES;
    if (change_rate && receiving && since_probe < timeout + RX_GRACE_MS)
      return false;
    this->waiting_ = false;
    if (change_rate) {
      this->candidate_ = this->candidate_ == BAUD_SLOW ? BAUD_FAST : BAUD_SLOW;
      this->rate_probes_ = 0;
    }
    return true;
  }

  /// The product query went out at now, after any wake pulse; its timeout starts here.
  void probe_sent(uint32_t now) {
    this->waiting_ = true;
    this->rate_proven_ = false;
    this->sent_at_ms_ = now;
    ++this->silent_probes_;
    if (this->rate_probes_ < SLOW_RATE_PROBES)
      ++this->rate_probes_;
  }

  /// A whole frame with a valid checksum, received after a probe. True for a product info that
  /// TuyaLowPowerProductInfo::parse() accepts, which locks the rate. Any other frame proves the rate and shows that
  /// the MCU is awake: the product query goes out again at this rate once the MCU pauses, at the fast pace. A product
  /// info that follows in the same read still locks. The loop reads frames before it polls probe_due(), so a frame
  /// read in the pass in which the timeout ends still counts for the current rate.
  bool frame_received(uint8_t command, const uint8_t *payload, size_t len, uint32_t now) {
    if (this->state_ != State::STATE_SEARCHING || !this->waiting_)
      return false;
    if (command == 0x01) {
      // An empty CMD01 is the module's own probe, echoed from TX to RX
      if (len == 0)
        return false;
      TuyaLowPowerProductInfo product{};
      if (product.parse(payload, len)) {
        this->state_ = State::STATE_LOCKED;
        this->waiting_ = false;
        return true;
      }
    }
    this->rate_proven_ = true;
    this->heard_at_ms_ = now;
    this->silent_probes_ = 0;
    return false;
  }

 protected:
  enum class State : uint8_t { STATE_OFF, STATE_ENABLED, STATE_SEARCHING, STATE_LOCKED };

  uint32_t candidate_{BAUD_SLOW};
  uint32_t sent_at_ms_{0};
  uint32_t silent_probes_{0};  // Probes since the MCU was last heard; picks the fast or slow pace
  uint32_t heard_at_ms_{0};    // Last frame that was not the product info
  uint8_t rate_probes_{0};     // Probes since the last rate change
  State state_{State::STATE_OFF};
  bool waiting_{false};      // A probe went out and its timeout has not passed
  bool rate_proven_{false};  // A frame arrived at the current rate since the last probe
};

}  // namespace esphome::tuya

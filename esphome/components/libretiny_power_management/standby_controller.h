#pragma once

#include "esphome/core/defines.h"

#ifdef USE_LIBRETINY_POWER_MANAGEMENT

#include <cstddef>
#include <cstdint>

#include "esphome/components/power_management/power_management.h"
#include "esphome/core/application.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "standby_policy.h"
#include "standby_state.h"

// Set by the build to the number of participants it registers
#ifndef LIBRETINY_POWER_MANAGEMENT_PARTICIPANT_COUNT
#define LIBRETINY_POWER_MANAGEMENT_PARTICIPANT_COUNT 0
#endif

namespace esphome::libretiny_power_management {

/// What ended a standby. Only for participants; an MCU driver decides itself what a wake means for its protocol.
struct StandbyResume {
  /// StandbyState::WAKE_* bits
  uint32_t reason{0};
  /// The chip did not sleep: the SDK refused (e.g. the WLAN driver still had received data to deliver)
  bool refused{false};
  bool expected_source{false};
  bool wake_gpio{false};
  bool wake_timer{false};
  /// Received network data woke the chip; only possible while the WLAN link stays up
  bool wake_wlan{false};
};

/// A participant owns its transactions, its IRQ setup and the end of its UART transmission. Registering does not
/// make it idle in the policy. A busy callback returns false and leaves its blocker set.
class StandbyParticipant {
 public:
  virtual ~StandbyParticipant() = default;
  /// Nonblocking drain of a service, called while other owners may still be busy. Never claims idle before the
  /// service is closed or drained.
  virtual void standby_preflight(bool requested) {}
  /// Only the UART/MCU participant can satisfy the required transport owner.
  virtual bool owns_uart() const { return false; }
  virtual uint32_t owned_services() const { return 0; }
  /// A connected network owner can veto before the MCU is told that the module may sleep.
  virtual bool may_quiesce() const { return true; }
  virtual bool prepare_for_standby() = 0;
  /// Called before the chip sleeps on request, once every participant prepared, with the time left until the timer
  /// wake of the current period. A participant that keeps a network connection alive without the CPU plans the sleep
  /// around the peer's own message and returns the wake timer this sleep must use as its backup; 0 leaves the timer
  /// to the controller. A non-zero timer is used as it is: the scheduler does not shorten it, see attempt_standby_().
  virtual uint32_t wake_timer_ms(uint32_t timer_left_ms) { return 0; }
  /// Called by the chip right before it sleeps on request, with the wake sources armed, before
  /// standby_committing(); false refuses this attempt. Must be quick, must not log and must not block.
  virtual bool commit_check() { return true; }
  /// Called once every check has passed, right before the chip sleeps; nothing can refuse standby after it.
  virtual void standby_committing() {}
  /// Called last before the chip sleeps on request, after the log has been sent; for a short wait that must end
  /// right before the sleep.
  virtual void standby_last_step() {}
  /// After a wake by received data: whether this participant planned that wake (e.g. it asked the peer to send
  /// then); the wake then counts as the timer wake.
  virtual bool planned_wake() { return false; }
  virtual void standby_cancelled() = 0;
  /// After a wake, for every participant before any standby_resumed() and before planned_wake(): work on the
  /// platform itself that must come before the participants use it again (diagnosis of the WLAN core, recovering
  /// it after a hang). Only reason and refused of the event are set. The MCU driver is told only afterwards, so its
  /// wake pulse and answer timeouts do not run while this works.
  virtual void standby_woke(const StandbyResume &event) {}
  virtual void standby_resumed(const StandbyResume &event) = 0;
};

/// Decides when the chip may sleep and makes it sleep, with the light sleep mode of the family:
/// - on request (LT_SLEEP_CAP_ENTER, e.g. XR806): once every owner has voted idle, it prepares the participants and
///   calls lt_light_sleep_enter() until the timer, the wake pin or received WiFi data wakes the chip;
/// - by itself while idle (LT_SLEEP_CAP_AUTO, e.g. BK7236): once every owner has voted idle, it prepares the
///   participants and allows light sleep until a wake (wake_from_isr()), the end of the request or an update. While
///   it is allowed, busy owners only bring back the normal rates of the main loop and the WiFi receiver.
class StandbyController final : public power_management::PowerManagementComponent {
 public:
  void set_wake_after_ms(uint32_t value) { this->wake_after_ms_ = value; }
  void set_quiet_ms(uint32_t value) { this->quiet_ms_ = value; }
  void set_min_awake_ms(uint32_t value) { this->min_awake_ms_ = value; }
  /// No standby before this uptime, so safe_mode can confirm the boot and OTA stays reachable after every restart.
  void set_boot_hold_ms(uint32_t value) { this->boot_hold_ms_ = value; }
  void set_wake_pin(uint8_t pin, bool falling) {
    this->wake_pin_ = pin;
    this->wake_falling_ = falling;
  }
  /// StandbyPolicy blockers of services this build does not have; they can never be busy.
  void set_absent_services(uint32_t value) { this->absent_services_ = value; }
  void set_external_sync_required(bool value) { this->external_sync_required_ = value; }
  void set_require_uart_participant(bool value) { this->require_uart_participant_ = value; }
  /// No other component requests standby (no MCU driver), so the controller requests it itself.
  void set_self_request(bool value) { this->self_request_ = value; }
  /// The WLAN link, the API connections and the listeners stay up during standby; received data wakes the chip.
  void set_stay_connected(bool value) { this->stay_connected_ = value; }
  void set_sleep_interval(uint8_t interval, uint8_t listen_interval) {
    this->sleep_interval_ = interval;
    this->listen_interval_ = listen_interval;
  }
  /// Main loop interval while every owner is idle, for chips that sleep by themselves
  void set_standby_loop_interval_ms(uint32_t value) { this->standby_loop_interval_ms_ = value; }

  // Read-only platform facts; protocol participants check their MCU's product info against them
  bool has_wake_pin() const { return this->wake_pin_ != NO_WAKE_PIN; }
  uint8_t wake_pin() const { return this->wake_pin_; }
  bool wake_falling() const { return this->wake_falling_; }
  bool requires_external_sync() const { return this->external_sync_required_; }
  bool stay_connected() const { return this->stay_connected_; }
  /// The chip sleeps on request (lt_light_sleep_enter), not by itself
  bool sleeps_on_request() const { return this->enter_mode_; }
  /// Time left until the timer wake of the current period. Network wakes do not restart the period.
  uint32_t timer_left_ms() const;
  /// Time left on the wake timer of the sleep being entered, which scheduled work may have shortened; for its commit
  uint32_t sleep_timer_left_ms() const;

  bool may_quiesce() const;
  bool services_quiesced() const;
  void request_preflight(bool requested);
  bool preflight_requested() const { return this->preflight_requested_; }
  bool register_participant(StandbyParticipant *participant);
  void request_standby(bool requested);
  /// A participant's wake input fired (chips that sleep by themselves): ends the standby on the next loop pass.
  /// Safe in an ISR.
  void wake_from_isr() {
    this->wake_pending_ = true;
    App.wake_loop_any_context();
  }

  /// The wake input fired and the controller has not handled it yet. A participant reads it with interrupts
  /// masked, so it cannot miss a wake that comes in while it switches a line off.
  bool wake_pending() const { return this->wake_pending_; }

  void setup() override;
  void loop() override;
  void dump_config() override;

  // Before the MCU driver's late setup, after the SDK's own power management init
  float get_setup_priority() const override { return setup_priority::DATA; }

 private:
  /// How a standby of a chip that sleeps by itself ended
  enum class AutoExit : uint8_t {
    /// The wake input fired: the participants get standby_resumed()
    AUTO_EXIT_WAKE,
    /// The requester ended the standby and restores its own state
    AUTO_EXIT_REQUEST_ENDED,
    /// An update or a service needs the chip awake: the participants get standby_cancelled()
    AUTO_EXIT_ABORT,
  };
  static bool commit_(void *arg);
  void loop_enter_mode_(uint32_t now);
  void loop_auto_mode_(uint32_t now);
  void attempt_auto_standby_();
  void leave_auto_standby_(AutoExit exit);
  void attempt_standby_();
  void cancel_prepared_(size_t prepared);
  bool is_any_transport_unowned_() const;
  void woke_(bool refused, uint32_t reason);
  void resumed_(uint32_t now, bool refused, uint32_t reason);
  void report_failure_();
  void set_auto_slow_rates_(bool slow);

  static constexpr uint8_t NO_WAKE_PIN = 0xFF;
  static constexpr uint32_t HANDSHAKE_PREFLIGHT_TIMEOUT_MS = 2000;
  static constexpr uint32_t PREFLIGHT_TIMEOUT_MS = 10000;

  // One slot per participant the build registers (request_participant_slot() in __init__.py)
  StaticVector<StandbyParticipant *, LIBRETINY_POWER_MANAGEMENT_PARTICIPANT_COUNT> participants_{};
  StandbyState state_{};
  uint32_t wake_after_ms_{3000};
  // millis() of the next timer wake; valid while timer_running_. millis() keeps counting while the chip sleeps.
  uint32_t timer_deadline_ms_{0};
  // millis() at which the wake timer of the sleep being entered ends
  uint32_t sleep_deadline_ms_{0};
  uint32_t quiet_ms_{250};
  uint32_t min_awake_ms_{5000};
  uint32_t boot_hold_ms_{0};
  uint32_t absent_services_{0};
  // Start of the current drain (services asked to close while some are still busy), for PREFLIGHT_TIMEOUT_MS
  uint32_t drain_since_ms_{0};
  uint32_t preflight_since_ms_{0};
  uint32_t standby_loop_interval_ms_{0};
  uint32_t awake_loop_interval_ms_{0};
  uint8_t wake_pin_{NO_WAKE_PIN};
  uint8_t sleep_interval_{1};
  uint8_t listen_interval_{0};
  bool wake_falling_{true};
  bool external_sync_required_{false};
  bool require_uart_participant_{false};
  bool self_request_{false};
  bool stay_connected_{false};
  bool enter_mode_{false};
  bool busy_{false};
  bool committed_{false};
  bool timer_running_{false};
  bool preflight_requested_{false};
  /// Light sleep is allowed (chips that sleep by themselves)
  bool auto_sleeping_{false};
  bool auto_slow_rates_{false};
  volatile bool wake_pending_{false};
};

/// nullptr when no controller is configured. This API stays generic; an MCU protocol (Tuya and others) belongs
/// to the MCU component.
StandbyController *standby_controller();

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT

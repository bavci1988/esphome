// Standby coordinator: no MCU protocol is handled here. The chip sleeps only when every transport owner has voted
// idle and, on chips that sleep on request, every participant has prepared its IO.
#include "esphome/core/defines.h"

#ifdef USE_LIBRETINY_POWER_MANAGEMENT

#include "standby_controller.h"

#include <libretiny.h>

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#ifdef USE_LOGGER
#include "esphome/components/logger/logger.h"
#endif

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm");

static_assert(StandbyState::WAKE_TIMER == LT_WAKE_TIMER && StandbyState::WAKE_PIN == LT_WAKE_PIN &&
                  StandbyState::WAKE_WIFI == LT_WAKE_WIFI && StandbyState::WAKE_OTHER == LT_WAKE_OTHER,
              "StandbyState wake bits must match lt_sleep.h");

StandbyPolicy &standby_policy() {
  static StandbyPolicy policy;
  return policy;
}

static StandbyController *active_controller = nullptr;
// Shortest timer wake, for a period that ran out while the chip was awake
static constexpr uint32_t MIN_TIMER_MS = 50;
// Services whose owners vote idle; the coordinator owns the other blockers
static constexpr uint32_t SERVICES = StandbyPolicy::NETWORK_BUSY | StandbyPolicy::API_BUSY | StandbyPolicy::OTA_BUSY |
                                     StandbyPolicy::MDNS_BUSY | StandbyPolicy::HTTP_BUSY | StandbyPolicy::MQTT_BUSY;
static constexpr uint32_t OWNED_BY_COORDINATOR =
    StandbyPolicy::SCHEDULER_BUSY | StandbyPolicy::WAKE_NOT_READY | StandbyPolicy::NOT_REQUESTED;

#ifdef USE_LOGGER
// The chip may stop the UART without waiting for the transmitter, which would cut off the last log line.
// Bytes that can be queued: a 128-byte TX FIFO plus the shift register.
static constexpr uint32_t LOG_UART_QUEUED_BYTES_MAX = 129;

/// Waits until the log UART has sent every byte. False if it is still sending after the time that `bytes` need
/// at the configured baud rate.
static bool drain_log_uart(uint32_t bytes = LOG_UART_QUEUED_BYTES_MAX) {
  if (logger::global_logger == nullptr || logger::global_logger->get_baud_rate() == 0)
    return true;
  const uint32_t baud = logger::global_logger->get_baud_rate();
  // LibreTiny's logger UART selection counts from 1 (0 is the default port)
  const uint8_t port = logger::global_logger->get_uart() - 1;
  return lt_uart_wait_tx_done(port, bytes * 10 * 1000 / baud + 2);
}
#endif

StandbyController *standby_controller() { return active_controller; }

bool StandbyController::register_participant(StandbyParticipant *participant) {
  if (participant == nullptr || this->busy_ || this->participants_.size() >= this->participants_.capacity())
    return false;
  for (size_t i = 0; i < this->participants_.size(); ++i) {
    if (this->participants_[i] == participant)
      return false;
  }
  this->participants_.push_back(participant);
  return true;
}

void StandbyController::request_preflight(bool requested) {
  if (requested && !this->preflight_requested_)
    this->preflight_since_ms_ = millis();
  this->preflight_requested_ = requested;
}

bool StandbyController::services_quiesced() const {
  return this->may_quiesce() && (standby_policy().blockers() & SERVICES) == 0;
}

void StandbyController::request_standby(bool requested) {
  // Only the application or the MCU driver requests standby, never a periodic platform timer
  standby_policy().request_standby(requested);
  // A driver that ends the standby times its next steps by the main loop, which must run at the normal rate again
  if (!requested && this->auto_sleeping_)
    this->leave_auto_standby_(AutoExit::AUTO_EXIT_REQUEST_ENDED);
}

void StandbyController::setup() {
  if (active_controller != nullptr) {
    this->mark_failed(LOG_STR("Only one standby controller"));
    return;
  }
  const uint32_t caps = lt_light_sleep_caps();
  this->enter_mode_ = (caps & LT_SLEEP_CAP_ENTER) != 0;
  if (!this->enter_mode_ && (caps & LT_SLEEP_CAP_AUTO) == 0) {
    this->mark_failed(LOG_STR("The chip does not support light sleep"));
    return;
  }
  active_controller = this;
  auto &p = standby_policy();
  p.request_standby(false);
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);
  // Only services absent from this build are idle from the start. A configured service has an owner that must
  // vote idle; there is no "everything is idle" shortcut.
  if (this->absent_services_ & StandbyPolicy::UART_BUSY)
    p.set_uart_idle(true);
  if (this->absent_services_ & StandbyPolicy::NETWORK_BUSY)
    p.set_network_idle(true);
  if (this->absent_services_ & StandbyPolicy::API_BUSY)
    p.set_api_idle(true);
  if (this->absent_services_ & StandbyPolicy::OTA_BUSY)
    p.set_ota_idle(true);
  if (this->absent_services_ & StandbyPolicy::MDNS_BUSY)
    p.set_mdns_idle(true);
  if (this->absent_services_ & StandbyPolicy::HTTP_BUSY)
    p.set_http_idle(true);
  if (this->absent_services_ & StandbyPolicy::MQTT_BUSY)
    p.set_mqtt_idle(true);
  if (this->external_sync_required_)
    p.require_external_mcu(true);
  if (this->enter_mode_) {
    // Applied with the next connection; chips that sleep by themselves switch it with the standby rates
    if (!lt_wifi_set_sleep_interval(this->sleep_interval_, this->listen_interval_))
      ESP_LOGW(TAG, "WiFi did not take sleep interval %u / listen interval %u", this->sleep_interval_,
               this->listen_interval_);
  } else {
    lt_light_sleep_allow(false);
  }
  this->state_.configure(this->quiet_ms_, this->min_awake_ms_);
  this->state_.boot(millis());
}

void StandbyController::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Standby:\n"
                "  Mode: %s\n"
                "  Timer: %" PRIu32 " ms; quiet: %" PRIu32 " ms; min awake: %" PRIu32 " ms\n"
                "  Sleep interval: %u; listen interval: %u\n"
                "  Network during standby: %s\n"
                "  Requested by: %s; external sync: %s",
                this->enter_mode_ ? LOG_STR_LITERAL("on request") : LOG_STR_LITERAL("by itself while idle"),
                this->wake_after_ms_, this->quiet_ms_, this->min_awake_ms_, this->sleep_interval_,
                this->listen_interval_,
                this->stay_connected_ ? LOG_STR_LITERAL("stays connected") : LOG_STR_LITERAL("parked"),
                this->self_request_ ? LOG_STR_LITERAL("itself") : LOG_STR_LITERAL("MCU driver"),
                YESNO(this->external_sync_required_));
  if (this->has_wake_pin())
    ESP_LOGCONFIG(TAG, "  Wake pin: %u (%s edge)", this->wake_pin_,
                  this->wake_falling_ ? LOG_STR_LITERAL("falling") : LOG_STR_LITERAL("rising"));
  if (this->boot_hold_ms_ != 0)
    ESP_LOGCONFIG(TAG, "  No standby before %" PRIu32 " s after boot (safe_mode boot check)",
                  this->boot_hold_ms_ / 1000);
}

bool StandbyController::is_any_transport_unowned_() const {
  if (!this->require_uart_participant_)
    return false;
  for (size_t i = 0; i < this->participants_.size(); ++i) {
    if (this->participants_[i]->owns_uart())
      return false;
  }
  return true;
}

bool StandbyController::may_quiesce() const {
  if (this->is_any_transport_unowned_())
    return false;
  const uint32_t required = SERVICES & ~this->absent_services_;
  uint32_t registered = 0;
  for (size_t i = 0; i < this->participants_.size(); ++i) {
    registered |= this->participants_[i]->owned_services();
    if (!this->participants_[i]->may_quiesce())
      return false;
  }
  // A configured service without an owner refuses standby; a missing owner is not "idle"
  return (registered & required) == required;
}

void StandbyController::loop() {
  if (this->busy_ || this->is_any_transport_unowned_())
    return;
  const uint32_t now = App.get_loop_component_start_time();
  if (this->boot_hold_ms_ != 0) {
    if (now < this->boot_hold_ms_) {
      // A request made meanwhile waits; its timeouts start when the hold ends
      this->drain_since_ms_ = now;
      this->preflight_since_ms_ = now;
      return;
    }
    ESP_LOGD(TAG, "Boot hold of %" PRIu32 " s over; standby allowed", this->boot_hold_ms_ / 1000);
    this->boot_hold_ms_ = 0;
  }
  if (this->self_request_ && !standby_policy().standby_requested())
    this->request_standby(true);
  if (this->preflight_requested_ && now - this->preflight_since_ms_ > HANDSHAKE_PREFLIGHT_TIMEOUT_MS) {
    ESP_LOGW(TAG, "MCU service preflight expired without confirmed drain");
    this->request_preflight(false);
  }
  if (this->enter_mode_) {
    this->loop_enter_mode_(now);
  } else {
    this->loop_auto_mode_(now);
  }
}

void StandbyController::loop_enter_mode_(uint32_t now) {
  auto &p = standby_policy();
  const bool requested = p.standby_requested();
  // Without an MCU driver the controller requests standby right after every wake; with the link parked, services
  // close only once the minimum awake time is over, so the device stays reachable for that long
  const bool draining = (requested || this->preflight_requested_) &&
                        (this->stay_connected_ || !this->self_request_ || this->state_.awake_hold_over(now));
  // Services cannot release their votes if the preflight runs only after every vote is already idle
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_preflight(draining);
  const bool all_owners_idle = (p.blockers() & ~OWNED_BY_COORDINATOR) == 0;
  if (!draining || all_owners_idle) {
    // The timeout covers only the drain, not the quiet time that follows it
    this->drain_since_ms_ = now;
  } else if (!this->stay_connected_ && now - this->drain_since_ms_ > PREFLIGHT_TIMEOUT_MS) {
    // With the link kept up no service is parked while a request waits, so a long wait costs nothing
    ESP_LOGW(TAG, "Standby preflight timed out; releasing service owners");
    this->request_standby(false);
    this->request_preflight(false);
    // Counts as a wake: a controller that requests standby itself drains again only after the minimum awake time
    this->state_.not_entered(now);
    this->drain_since_ms_ = now;
    for (size_t i = 0; i < this->participants_.size(); ++i)
      this->participants_[i]->standby_preflight(false);
    return;
  }
  if (this->state_.due(now, p.generation(), requested, all_owners_idle))
    this->attempt_standby_();
}

void StandbyController::loop_auto_mode_(uint32_t now) {
  auto &p = standby_policy();
  const bool requested = p.standby_requested();
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_preflight(requested || this->preflight_requested_);
  const uint32_t blockers = p.blockers();
  if (this->auto_sleeping_) {
    if (this->wake_pending_) {
      this->leave_auto_standby_(AutoExit::AUTO_EXIT_WAKE);
    } else if (!this->may_quiesce()) {
      // An update started, or a service cannot let the chip sleep any more (e.g. the setup access point)
      this->leave_auto_standby_(AutoExit::AUTO_EXIT_ABORT);
    } else {
      // The chip wakes for every packet and timer by itself, so a busy owner only needs the normal rates
      this->set_auto_slow_rates_((blockers & ~OWNED_BY_COORDINATOR) == 0);
    }
    return;
  }
  if (this->wake_pending_) {
    // The wake input fired while the chip was awake or while an attempt was being prepared: the MCU has something
    // to say, so the chip stays awake for the minimum awake time first
    this->wake_pending_ = false;
    this->state_.not_entered(now);
    return;
  }
  const bool all_owners_idle = (blockers & ~OWNED_BY_COORDINATOR) == 0;
  if (this->state_.due(now, p.generation(), requested, all_owners_idle))
    this->attempt_auto_standby_();
}

void StandbyController::attempt_auto_standby_() {
  size_t prepared = 0;
  bool ready = true;
  for (size_t i = 0; i < this->participants_.size() && ready; ++i) {
    ++prepared;
    ready = this->participants_[i]->prepare_for_standby();
  }
  if (!ready || !standby_policy().standby_requested()) {
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    return;
  }
  // The same last check as before a requested sleep: a line that became busy after its owner voted idle refuses
  for (size_t i = 0; i < this->participants_.size(); ++i) {
    if (!this->participants_[i]->commit_check()) {
      this->cancel_prepared_(prepared);
      this->state_.postpone();
      return;
    }
  }
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_committing();
  if (this->wake_pending_) {
    // The wake input fired before or while the participants were prepared; the flag stays set for the next loop
    // pass, which keeps the chip awake
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    ESP_LOGD(TAG, "Standby cancelled by the wake input");
    return;
  }
  lt_light_sleep_allow(true);
  // A wake after the check above is seen by the next loop pass, which ends the standby
  this->auto_sleeping_ = true;
  this->set_auto_slow_rates_(true);
  ESP_LOGD(TAG, "Standby: the chip may sleep, Wi-Fi stays connected");
}

void StandbyController::leave_auto_standby_(AutoExit exit) {
  lt_light_sleep_allow(false);
  this->auto_sleeping_ = false;
  this->wake_pending_ = false;
  this->set_auto_slow_rates_(false);
  this->state_.finished(millis(), true);
  standby_policy().request_standby(false);
  switch (exit) {
    case AutoExit::AUTO_EXIT_REQUEST_ENDED:
      // The driver that ended the request restores its own state and knows what to tell its peer
      ESP_LOGD(TAG, "Standby ended by the request");
      return;
    case AutoExit::AUTO_EXIT_ABORT:
      // Every participant was prepared and committed; each gets its state back
      this->cancel_prepared_(this->participants_.size());
      ESP_LOGD(TAG, "Standby ended: an update or a service needs the chip awake");
      return;
    case AutoExit::AUTO_EXIT_WAKE:
      break;
  }
  this->woke_(false, StandbyState::WAKE_PIN);
  StandbyResume resume{};
  resume.reason = StandbyState::WAKE_PIN;
  resume.expected_source = true;
  resume.wake_gpio = true;
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_resumed(resume);
  ESP_LOGD(TAG, "Standby ended by the wake input");
}

void StandbyController::set_auto_slow_rates_(bool slow) {
  if (slow == this->auto_slow_rates_)
    return;
  this->auto_slow_rates_ = slow;
  if (slow) {
    this->awake_loop_interval_ms_ = App.get_loop_interval();
    if (this->standby_loop_interval_ms_ != 0)
      App.set_loop_interval(this->standby_loop_interval_ms_);
    if (!lt_wifi_set_sleep_interval(this->sleep_interval_, this->listen_interval_))
      ESP_LOGW(TAG, "WiFi did not take sleep interval %u", this->sleep_interval_);
  } else {
    App.set_loop_interval(this->awake_loop_interval_ms_);
    lt_wifi_set_sleep_interval(1, this->listen_interval_);
  }
}

void StandbyController::cancel_prepared_(size_t prepared) {
  while (prepared > 0) {
    --prepared;
    this->participants_[prepared]->standby_cancelled();
  }
}

static uint32_t time_until(uint32_t deadline_ms) {
  const int32_t left = static_cast<int32_t>(deadline_ms - millis());
  return left <= static_cast<int32_t>(MIN_TIMER_MS) ? MIN_TIMER_MS : static_cast<uint32_t>(left);
}

uint32_t StandbyController::timer_left_ms() const {
  return this->timer_running_ ? time_until(this->timer_deadline_ms_) : this->wake_after_ms_;
}

uint32_t StandbyController::sleep_timer_left_ms() const { return time_until(this->sleep_deadline_ms_); }

// Runs with the wake sources armed, right before the chip sleeps. The lock-free policy fence rejects any activity
// or vote change during the final admission; the sleep locks still guard the producers on other tasks.
bool StandbyController::commit_(void *arg) {
  auto *self = static_cast<StandbyController *>(arg);
  // A participant whose line became busy after it voted idle (e.g. the MCU started to send) refuses. The fence
  // below runs after these checks, so it also sees a vote that changed while they ran.
  for (size_t i = 0; i < self->participants_.size(); ++i) {
    if (!self->participants_[i]->commit_check())
      return false;
  }
  auto &p = standby_policy();
  p.set_wake_source_ready(true);
  p.set_scheduler_idle(true);
  const uint32_t epoch = p.generation();
  if (!p.begin_commit(epoch) || !p.commit_valid(epoch))
    return false;
  // Nothing can refuse standby from here on, except the SDK itself
  self->committed_ = true;
  for (size_t i = 0; i < self->participants_.size(); ++i)
    self->participants_[i]->standby_committing();
#ifdef USE_LOGGER
  // A participant may have logged above; give that line time to leave the UART
  (void) drain_log_uart();
#endif
  for (size_t i = 0; i < self->participants_.size(); ++i)
    self->participants_[i]->standby_last_step();
  return true;
}

void StandbyController::attempt_standby_() {
  // Work due sooner than the shortest sleep runs first. Checked before the participants are prepared, so the attempt
  // simply comes a few loop passes later: cancelling them costs a new quiet interval, and an MCU asked again.
  // Intervals in whole seconds keep the same phase to wakes in whole seconds, so this would hit cycle after cycle.
  const optional<uint32_t> due_work = App.scheduler.next_schedule_in(millis());
  if (due_work.has_value() && *due_work < MIN_TIMER_MS)
    return;
  this->busy_ = true;
  auto &p = standby_policy();
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);

  const uint32_t before_clients = p.generation();
  size_t prepared = 0;
  bool ready = true;
  for (size_t i = 0; i < this->participants_.size() && ready; ++i) {
    // A protocol participant may queue its own last message, then return false until it has been sent
    ++prepared;
    ready = this->participants_[i]->prepare_for_standby();
  }
  // A client that sent UART bytes or changed a vote while preparing gets another full quiet interval
  ready = ready && before_clients == p.generation() && p.standby_requested();
#ifdef USE_LOGGER
  // Before the wake sources are armed, so a log UART that is still sending postpones the attempt instead of
  // counting as a failed one. A cancelled attempt can keep the chip awake until the MCU speaks again, so this waits
  // several times what a full FIFO needs.
  ready = ready && drain_log_uart(4 * LOG_UART_QUEUED_BYTES_MAX);
#endif
  if (!ready) {
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    this->busy_ = false;
    return;
  }

  // The wake timer always runs, also with a wake pin. Its period runs on millis(), which keeps counting while the
  // chip sleeps, so frequent network wakes do not restart it. Only a timer wake does.
  if (!this->timer_running_) {
    this->timer_deadline_ms_ = millis() + this->wake_after_ms_;
    this->timer_running_ = true;
  }
  lt_sleep_config_t config{};
  config.timer_ms = this->timer_left_ms();
  const optional<uint32_t> next_work = App.scheduler.next_schedule_in(millis());
  if (next_work.has_value() && *next_work < MIN_TIMER_MS) {
    // Work that preparing the participants took long enough for: let the scheduler run it, then try again
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    this->busy_ = false;
    return;
  }
  // A participant that keeps the connection alive without the CPU (the XR806 WLAN firmware keepalive) ends this sleep
  // with the peer's own message and sets the timer as a backup behind it. That timer must stay as it is:
  // - The scheduler must not shorten it. Every polling component has an interval (an uptime sensor: 60 s), so the
  //   chip would wake for it after a minute instead of the period, with one keepalive frame instead of about 23 and
  //   the MCU read on every wake; on the TRV16 several times the time awake per hour.
  // - It must not end the sleep before the peer's message. A wake by the CPU's own timer while the WLAN firmware
  //   held the connection left the WLAN core unable to answer ("Device cannot wakeup"); a wake by received data never
  //   did. Work that came due meanwhile runs after the wake, as it always did before this controller.
  uint32_t planned_timer_ms = 0;
  for (size_t i = 0; i < this->participants_.size() && planned_timer_ms == 0; ++i)
    planned_timer_ms = this->participants_[i]->wake_timer_ms(config.timer_ms);
  if (planned_timer_ms != 0) {
    config.timer_ms = planned_timer_ms;
  } else if (next_work.has_value() && *next_work < config.timer_ms) {
    // Work the scheduler has due earlier wakes the chip for it; the period of the timer keeps running
    config.timer_ms = *next_work;
  }
  // The chip's timer counts from the call below, so commit and the SDK's entry do not move it later
  this->sleep_deadline_ms_ = millis() + config.timer_ms;
  config.pin = this->has_wake_pin() ? this->wake_pin_ : -1;
  config.pin_high = !this->wake_falling_;
  config.commit = &StandbyController::commit_;
  config.arg = this;
  this->committed_ = false;
  uint32_t reason = 0;
  lt_sleep_status_t status;
  {
    // Time spent asleep is not a main loop stall
    UnavoidableBlockingScope sleeping;
    status = lt_light_sleep_enter(&config, &reason);
  }
  p.end_commit();
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);
  p.request_standby(false);
  // The loop's timestamp is from before the sleep
  const uint32_t now = millis();

  if (status == LT_SLEEP_OK || (status == LT_SLEEP_REFUSED && this->committed_)) {
    this->resumed_(now, status != LT_SLEEP_OK, reason);
    this->busy_ = false;
    return;
  }
  this->cancel_prepared_(prepared);
  switch (status) {
    case LT_SLEEP_PIN_BUSY:
      // The MCU raised its wake line at the last moment, or the pin is used otherwise
      ESP_LOGD(TAG, "Wake pin busy or already active; standby postponed");
      this->state_.not_entered(now);
      break;
    case LT_SLEEP_REFUSED:
      // Activity at the last moment
      this->state_.not_entered(now);
      break;
    default:
      ESP_LOGE(TAG, "Standby failed (%d)", static_cast<int>(status));
      this->state_.finished(now, false);
      this->report_failure_();
      break;
  }
  this->busy_ = false;
}

void StandbyController::report_failure_() {
  ESP_LOGW(TAG, "Standby attempt failed (%u in a row); next attempt after %" PRIu32 " s awake",
           static_cast<unsigned>(this->state_.failures()), this->state_.awake_hold_ms() / 1000);
  this->status_set_warning();
}

void StandbyController::woke_(bool refused, uint32_t reason) {
  StandbyResume woke{};
  woke.reason = reason;
  woke.refused = refused;
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_woke(woke);
}

void StandbyController::resumed_(uint32_t now, bool refused, uint32_t reason) {
  this->woke_(refused, reason);
  auto &p = standby_policy();
  const bool expected = StandbyState::expected_wake(refused, reason, this->has_wake_pin(), this->stay_connected_);
  if (refused && !expected) {
    // The SDK did not let the chip sleep, e.g. a sleep lock was still held
    if (this->state_.pm_refused(now))
      this->report_failure_();
  } else {
    this->state_.finished(now, expected);
    if (expected) {
      this->status_clear_warning();
    } else {
      this->report_failure_();
    }
  }
  // Every participant judges the wake itself; the MCU driver decides what to tell the MCU
  if ((this->absent_services_ & StandbyPolicy::UART_BUSY) == 0)
    p.set_uart_idle(false);
  if (this->external_sync_required_)
    p.set_mcu_synchronized(false);
  if ((this->absent_services_ & StandbyPolicy::NETWORK_BUSY) == 0)
    p.set_network_idle(false);
  if ((this->absent_services_ & StandbyPolicy::API_BUSY) == 0)
    p.set_api_idle(false);
  if ((this->absent_services_ & StandbyPolicy::OTA_BUSY) == 0)
    p.set_ota_idle(false);
  if ((this->absent_services_ & StandbyPolicy::MDNS_BUSY) == 0)
    p.set_mdns_idle(false);
  if ((this->absent_services_ & StandbyPolicy::HTTP_BUSY) == 0)
    p.set_http_idle(false);
  if ((this->absent_services_ & StandbyPolicy::MQTT_BUSY) == 0)
    p.set_mqtt_idle(false);

  StandbyResume resume{};
  resume.reason = reason;
  resume.refused = refused;
  resume.expected_source = expected;
  // A timer wake ends the period only once its deadline is reached; an earlier one was for the scheduler
  const bool deadline_reached = !this->timer_running_ || static_cast<int32_t>(this->timer_deadline_ms_ - now) <=
                                                             static_cast<int32_t>(MIN_TIMER_MS);
  resume.wake_timer = (reason & StandbyState::WAKE_TIMER) != 0 && deadline_reached;
  resume.wake_gpio = (reason & StandbyState::WAKE_PIN) != 0;
  resume.wake_wlan = (reason & StandbyState::WAKE_WIFI) != 0;
  if (resume.wake_wlan && !resume.wake_timer) {
    for (size_t i = 0; i < this->participants_.size(); ++i) {
      if (this->participants_[i]->planned_wake()) {
        resume.wake_timer = true;
        ESP_LOGD(TAG, "Planned wake by the network");
        break;
      }
    }
  }
  if (resume.wake_timer)
    this->timer_running_ = false;
  for (size_t i = 0; i < this->participants_.size(); ++i)
    this->participants_[i]->standby_resumed(resume);
  // With the link kept up every received packet ends a standby; keep those wakes out of the INFO log
  if (expected && this->stay_connected_) {
    ESP_LOGV(TAG, "Standby ended: refused=%d reason=0x%08" PRIx32, refused, reason);
  } else {
    ESP_LOGI(TAG, "Standby ended: refused=%d reason=0x%08" PRIx32 " expected=%d", refused, reason, expected);
  }
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT

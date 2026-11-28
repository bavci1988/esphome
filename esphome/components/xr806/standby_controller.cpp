// XR806 production-side suspend coordinator: no MCU protocol is handled here.
// Hardware entry remains opt-in and fail-closed until every transport owner
// independently votes idle AND a registered participant prepares the IO.
#include "esphome/core/defines.h"

#ifdef USE_XR806_STANDBY_CONTROLLER

extern "C" {
#include "xr_config.h"
}

#if !defined(CONFIG_PM) || !defined(CONFIG_PM_WAKELOCKS) || !defined(CONFIG_STANDBY_RET_SRAM_ALL)
#error "XR806 standby requires PM, PM wakelocks and full SRAM retention"
#endif
#if !defined(CONFIG_CHIP_ARCH_VER) || CONFIG_CHIP_ARCH_VER != 3
#error "XR806 standby wake GPIO mapping requires architecture v3"
#endif

#include "standby_controller.h"
#include "lowpower_policy.h"
#include "wlan_sleep_diag.h"
#include "wlan_mib.h"
#include "wlan_power.h"
#ifdef USE_XR806_API_KEEPALIVE_OFFLOAD
#include "api_keepalive_offload.h"
#include "wlan_fw_swap.h"
#endif

#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

extern "C" {
#include "driver/chip/hal_gpio.h"
#include "driver/chip/hal_prcm.h"
#include "driver/chip/hal_rtc.h"
#include "driver/chip/hal_wakeup.h"
#include "pm/pm.h"
#include "sys/xr_debug.h"
}

#ifdef USE_XR806_STANDBY_HTTP_CLIENT
#include "esphome/components/http_request/http_request_xr806.h"
#endif
#ifdef USE_LOGGER
#include "esphome/components/logger/logger.h"
extern "C" {
#include "driver/chip/hal_uart.h"
}
#endif

namespace esphome::xr806 {

ESPHOME_LOG_TAG(TAG, "xr806.standby");

static XR806StandbyController *active_controller = nullptr;
// A wake line the MCU does not drive needs time after the pull resistor is switched on before it reads idle.
static constexpr uint32_t WAKE_INPUT_SETTLE_US = 100;
// Shortest timer wake, for a period that ran out while the module was awake.
static constexpr uint32_t MIN_TIMER_MS = 50;

#ifdef USE_LOGGER
// The SDK UART suspend does not wait for the transmitter, so the last log line would be cut off.
// Bytes that can be queued: the TX FIFO (at most 128) plus the shift register.
static constexpr uint32_t LOG_UART_QUEUED_BYTES_MAX = 129;

/// Waits until the log UART has sent every byte, including the shift register. False if it is still sending
/// after the time that `bytes` need at the configured baud rate.
static bool drain_log_uart(uint32_t bytes = LOG_UART_QUEUED_BYTES_MAX) {
  if (logger::global_logger == nullptr || logger::global_logger->get_baud_rate() == 0)
    return true;
  const uint32_t baud = logger::global_logger->get_baud_rate();
  const uint32_t timeout_ms = bytes * 10 * 1000 / baud + 2;
  UART_T *uart = HAL_UART_GetInstance(UART2_ID);
  const uint32_t start = millis();
  while ((uart->LINE_STATUS & UART_TX_EMPTY_BIT) == 0) {
    if (millis() - start > timeout_ms)
      return false;
  }
  return true;
}
#endif

XR806StandbyController *standby_controller() { return active_controller; }

bool XR806StandbyController::register_participant(XR806StandbyParticipant *participant) {
  if (participant == nullptr || this->busy_ || this->participant_count_ >= MAX_PARTICIPANTS)
    return false;
  for (size_t i = 0; i < this->participant_count_; ++i) {
    if (this->participants_[i] == participant)
      return false;
  }
  this->participants_[this->participant_count_++] = participant;
  return true;
}

void XR806StandbyController::request_preflight(bool requested) {
  if (requested && !this->preflight_requested_)
    this->preflight_since_ms_ = millis();
  this->preflight_requested_ = requested;
}

bool XR806StandbyController::services_quiesced() const {
  const uint32_t busy = XR806LowPowerPolicy::NETWORK_BUSY | XR806LowPowerPolicy::API_BUSY |
                        XR806LowPowerPolicy::OTA_BUSY | XR806LowPowerPolicy::MDNS_BUSY |
                        XR806LowPowerPolicy::HTTP_BUSY | XR806LowPowerPolicy::MQTT_BUSY;
  return this->may_quiesce() && (lowpower_policy().blockers() & busy) == 0;
}

void XR806StandbyController::request_standby(bool requested) {
  // Only the application or MCU driver may request entry, never a periodic
  // platform timer. A preflight must finish within a bounded 10s interval.
  auto &policy = lowpower_policy();
  if (requested && !policy.standby_requested())
    this->request_since_ms_ = millis();
  policy.request_standby(requested);
}

void XR806StandbyController::setup() {
  if (active_controller != nullptr) {
    this->mark_failed();
    return;
  }
  active_controller = this;
  // The SDK's power management prints several lines on every standby; keep only its warnings and errors.
  pm_set_debug_mask(ROM_WRN_MASK | ROM_ERR_MASK | ROM_ABORT_MASK);
  auto &p = lowpower_policy();
  p.request_standby(false);
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);
  // These votes are cleared only for components absent from this build.
  // When a transport exists, its owner must vote idle; no generic
  // "everything is idle" shortcut is permitted.
  if (this->no_uart_)
    p.set_uart_idle(true);
  if (this->no_network_)
    p.set_network_idle(true);
  if (this->no_api_)
    p.set_api_idle(true);
  if (this->no_ota_)
    p.set_ota_idle(true);
  if (this->no_mdns_)
    p.set_mdns_idle(true);
  if (this->no_http_)
    p.set_http_idle(true);
  if (this->no_mqtt_)
    p.set_mqtt_idle(true);
  if (this->external_sync_required_)
    p.require_external_mcu(true);
  this->state_.configure(this->quiet_ms_, this->min_awake_ms_);
  this->state_.boot(millis());
}

void XR806StandbyController::dump_config() {
  ESP_LOGCONFIG(TAG, "XR806 guarded standby coordinator:");
  ESP_LOGCONFIG(TAG, "  Trigger: explicit application request only");
  ESP_LOGCONFIG(TAG, "  Timer: %u ms; quiet: %u ms; min awake: %u ms", static_cast<unsigned>(this->wake_after_ms_),
                static_cast<unsigned>(this->quiet_ms_), static_cast<unsigned>(this->min_awake_ms_));
  if (this->boot_hold_ms_ != 0) {
    ESP_LOGCONFIG(TAG, "  No standby before %u s after boot (safe_mode boot check)",
                  static_cast<unsigned>(this->boot_hold_ms_ / 1000));
  }
  ESP_LOGCONFIG(TAG, "  Network during standby: %s",
                this->stay_connected_ ? LOG_STR_LITERAL("stays connected") : LOG_STR_LITERAL("parked"));
  ESP_LOGCONFIG(TAG, "  External sync: %s; required UART participant: %s",
                this->external_sync_required_ ? LOG_STR_LITERAL("yes") : LOG_STR_LITERAL("no"),
                this->require_uart_participant_ ? LOG_STR_LITERAL("yes") : LOG_STR_LITERAL("no"));
}

bool XR806StandbyController::is_any_transport_unowned_() const {
  if (!this->require_uart_participant_)
    return false;
  for (size_t i = 0; i < this->participant_count_; ++i) {
    if (this->participants_[i]->owns_uart())
      return false;
  }
  return true;
}

bool XR806StandbyController::may_quiesce() const {
  if (this->is_any_transport_unowned_())
    return false;
#ifdef USE_XR806_STANDBY_HTTP_CLIENT
  // A queued request, or a response still being read, would lose its connection.
  if (http_request::HttpRequestXR806::any_busy())
    return false;
#endif
  const uint32_t required =
      (this->no_network_ ? 0u : XR806LowPowerPolicy::NETWORK_BUSY) |
      (this->no_api_ ? 0u : XR806LowPowerPolicy::API_BUSY) | (this->no_ota_ ? 0u : XR806LowPowerPolicy::OTA_BUSY) |
      (this->no_mdns_ ? 0u : XR806LowPowerPolicy::MDNS_BUSY) | (this->no_http_ ? 0u : XR806LowPowerPolicy::HTTP_BUSY) |
      (this->no_mqtt_ ? 0u : XR806LowPowerPolicy::MQTT_BUSY);
  uint32_t registered = 0;
  for (size_t i = 0; i < this->participant_count_; ++i) {
    registered |= this->participants_[i]->owned_services();
    if (!this->participants_[i]->may_quiesce())
      return false;
  }
  // If OTA/mDNS/API/WLAN is configured without a real lifecycle owner,
  // refusing standby is mandatory; a missing owner isn't "idle".
  return (registered & required) == required;
}

void XR806StandbyController::loop() {
  if (this->busy_ || this->state_.disabled() || this->is_any_transport_unowned_())
    return;
  if (this->boot_hold_ms_ != 0) {
    const uint32_t now = millis();
    if (now < this->boot_hold_ms_) {
      // A request made meanwhile waits; its timeouts start when the hold ends.
      this->request_since_ms_ = now;
      this->preflight_since_ms_ = now;
      return;
    }
    ESP_LOGD(TAG, "Boot hold of %" PRIu32 " s over; standby allowed", this->boot_hold_ms_ / 1000);
    this->boot_hold_ms_ = 0;
  }

  auto &p = lowpower_policy();
  if (this->preflight_requested_ &&
      static_cast<uint32_t>(millis() - this->preflight_since_ms_) > HANDSHAKE_PREFLIGHT_TIMEOUT_MS) {
    ESP_LOGW(TAG, "MCU CMD38 service preflight expired without confirmed drain");
    this->request_preflight(false);
  }
  // With the link kept up no service is parked while a request waits, so a long wait costs nothing.
  if (!this->stay_connected_ && p.standby_requested() &&
      static_cast<uint32_t>(millis() - this->request_since_ms_) > PREFLIGHT_TIMEOUT_MS) {
    ESP_LOGW(TAG, "Suspend preflight timed out; releasing service owners and refusing PM entry");
    this->request_standby(false);
    this->state_.postpone();
  }
  // Services cannot release API/mDNS/WLAN votes if preflight runs only
  // after all votes are already idle. No PM call is made here.
  const bool draining = p.standby_requested() || this->preflight_requested_;
  for (size_t i = 0; i < this->participant_count_; ++i)
    this->participants_[i]->standby_preflight(draining);
  const uint32_t blockers = p.blockers();
  constexpr uint32_t OWNED_BY_COORDINATOR =
      XR806LowPowerPolicy::SCHEDULER_BUSY | XR806LowPowerPolicy::WAKE_NOT_READY | XR806LowPowerPolicy::NOT_REQUESTED;
  const bool all_owners_idle = (blockers & ~OWNED_BY_COORDINATOR) == 0;
  if (this->state_.due(millis(), p.generation(), p.standby_requested(), all_owners_idle))
    this->attempt_standby_();
}

void XR806StandbyController::cancel_prepared_(size_t prepared) {
  while (prepared > 0) {
    --prepared;
    this->participants_[prepared]->standby_cancelled();
  }
}

bool XR806StandbyController::wake_input_active_() const {
  if (!this->has_wake_pin_)
    return false;
  const auto pin = static_cast<GPIO_Pin>(this->wake_pin_);
  GPIO_InitParam previous{};
  HAL_GPIO_GetConfig(GPIO_PORT_A, pin, &previous);
  // An output or another component's interrupt is refused later in attempt_standby_().
  if (previous.mode == GPIOx_Pn_F1_OUTPUT || previous.mode == GPIOx_Pn_F6_EINT)
    return false;
  GPIO_InitParam input = previous;
  input.mode = GPIOx_Pn_F0_INPUT;
  input.pull = this->wake_falling_ ? GPIO_PULL_UP : GPIO_PULL_DOWN;
  HAL_GPIO_Init(GPIO_PORT_A, pin, &input);
  delayMicroseconds(WAKE_INPUT_SETTLE_US);
  const GPIO_PinState level = HAL_GPIO_ReadPin(GPIO_PORT_A, pin);
  HAL_GPIO_Init(GPIO_PORT_A, pin, &previous);
  return this->wake_falling_ ? level == GPIO_PIN_LOW : level == GPIO_PIN_HIGH;
}

void XR806StandbyController::attempt_standby_() {
  if (this->busy_)
    return;
#ifdef USE_XR806_STANDBY_HTTP_CLIENT
  if (http_request::HttpRequestXR806::any_busy()) {
    this->state_.postpone();
    return;
  }
#endif
  // Right after asking to sleep the MCU may still hold its wake line for a moment. Wait one more quiet
  // interval instead of refusing, which would withdraw the MCU's consent until it is active again.
  if (this->wake_input_active_()) {
    this->state_.postpone();
    return;
  }
  this->busy_ = true;
  auto &p = lowpower_policy();
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);

  const uint32_t before_clients = p.generation();
  size_t prepared = 0;
  for (size_t i = 0; i < this->participant_count_; ++i) {
    // A protocol participant may queue its own final notification, then
    // return false until UART TX and pending status processing have drained.
    ++prepared;
    if (!this->participants_[i]->prepare_for_standby()) {
      this->cancel_prepared_(prepared);
      this->state_.postpone();
      this->busy_ = false;
      return;
    }
  }

#ifdef USE_XR806_API_KEEPALIVE_OFFLOAD
  // A suspend that the WLAN driver refuses costs seconds awake. Waiting here does not cancel the attempt: a
  // cancelled one withdraws the MCU's sleep request, and the module then stays awake until the MCU asks again.
  // Activity during the wait is caught by the check below.
  keepalive_offload_wait_for_driver();
#endif
  // If a client sent UART bytes or changed any PM vote while preparing,
  // give the buses another full quiet interval, rather than racing PM entry.
  if (before_clients != p.generation() || !p.standby_requested()) {
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    this->busy_ = false;
    return;
  }
#ifdef USE_LOGGER
  // Before the wake sources are armed, so a log UART that is still sending postpones the attempt
  // instead of counting as a failed one. Postponing cancels the attempt, and after a cancelled attempt the
  // module can stay awake until the MCU speaks again, so this waits several times what a full FIFO needs.
  if (!drain_log_uart(4 * LOG_UART_QUEUED_BYTES_MAX)) {
    this->cancel_prepared_(prepared);
    this->state_.postpone();
    this->busy_ = false;
    return;
  }
#endif

  const int wake_io = this->has_wake_pin_ ? static_cast<int>(this->wake_pin_) - 10 : -1;
  GPIO_InitParam previous_gpio{};
  bool gpio_armed = false;
  bool timer_armed = false;
  bool pm_called = false;
  [[maybe_unused]] bool wlan_failed = false;
  int result = -1;
  uint32_t event = 0;
  uint32_t commit_epoch = 0;

  // Always retain a hardware wake timer as fallback, including on PA20 wake. Its period runs on the RTC counter,
  // which keeps counting in standby, so frequent network wakes do not restart it. Only a timer wake does.
  {
    const uint64_t now_us = HAL_RTC_GetFreeRunTime();
    if (this->timer_deadline_us_ == 0)
      this->timer_deadline_us_ = now_us + static_cast<uint64_t>(this->wake_after_ms_) * 1000;
    const int64_t left_us = static_cast<int64_t>(this->timer_deadline_us_ - now_us);
    const uint32_t timer_ms = left_us <= static_cast<int64_t>(MIN_TIMER_MS) * 1000
                                  ? MIN_TIMER_MS
                                  : static_cast<uint32_t>(static_cast<uint64_t>(left_us) / 1000);
    if (HAL_Wakeup_SetTimer_mS(timer_ms) != 0) {
      ESP_LOGE(TAG, "No hardware timer wake source; standby refused");
      goto abort;
    }
  }
  timer_armed = true;

  if (this->has_wake_pin_) {
    const auto pin = static_cast<GPIO_Pin>(this->wake_pin_);
    HAL_GPIO_GetConfig(GPIO_PORT_A, pin, &previous_gpio);
    // We cannot snapshot another component's IRQ callback via
    // HAL_GPIO_GetConfig(). Never hijack an already active EINT/output mux.
    if (previous_gpio.mode == GPIOx_Pn_F6_EINT && !this->wake_pin_seen_free_) {
      // Pin settings survive a restart: this is the wake interrupt of a standby that a reset cut short.
      ESP_LOGW(TAG, "Wake PA%u still in interrupt mode from before the restart; releasing it",
               static_cast<unsigned>(this->wake_pin_));
      previous_gpio.mode = GPIOx_Pn_F0_INPUT;
      HAL_GPIO_Init(GPIO_PORT_A, pin, &previous_gpio);
    }
    if (previous_gpio.mode == GPIOx_Pn_F6_EINT || previous_gpio.mode == GPIOx_Pn_F1_OUTPUT) {
      ESP_LOGE(TAG, "Wake PA%u already owned by IRQ/output client; refusing standby",
               static_cast<unsigned>(this->wake_pin_));
      goto abort;
    }
    this->wake_pin_seen_free_ = true;
    GPIO_InitParam eint = previous_gpio;
    eint.mode = GPIOx_Pn_F6_EINT;
    eint.pull = this->wake_falling_ ? GPIO_PULL_UP : GPIO_PULL_DOWN;
    HAL_GPIO_Init(GPIO_PORT_A, pin, &eint);
    gpio_armed = true;
    // An already asserted MCU wake level must not trigger an immediate
    // suspend/resume loop or hide pending UART work.
    delayMicroseconds(WAKE_INPUT_SETTLE_US);
    const GPIO_PinState level = HAL_GPIO_ReadPin(GPIO_PORT_A, pin);
    if ((this->wake_falling_ && level == GPIO_PIN_LOW) || (!this->wake_falling_ && level == GPIO_PIN_HIGH)) {
      ESP_LOGW(TAG, "Wake input already active; standby refused");
      goto abort;
    }
    HAL_Wakeup_SetIO(static_cast<uint32_t>(wake_io),
                     this->wake_falling_ ? WKUPIO_WK_MODE_FALLING_EDGE : WKUPIO_WK_MODE_RISING_EDGE, eint.pull);
    HAL_PRCM_SetWakeupDebClk0(0);
    HAL_PRCM_SetWakeupIOxDebSrc(static_cast<uint32_t>(wake_io), 0);
    HAL_PRCM_SetWakeupIOxDebounce(static_cast<uint32_t>(wake_io), 1);
  }

  if (!HAL_Wakeup_CheckIOMode()) {
    ESP_LOGE(TAG, "Wake GPIO not in EINT mode; standby refused");
    goto abort;
  }

  p.set_wake_source_ready(true);
  p.set_scheduler_idle(true);
  // The lock-free policy fence rejects any activity/vote transition during
  // final admission. Physical producers still require SDK PM wake locks:
  // this is NOT a replacement for atomic HAL/RTOS critical sections.
  commit_epoch = p.generation();
  if (!p.begin_commit(commit_epoch))
    goto abort;
  if (!p.commit_valid(commit_epoch))
    goto abort;

  for (size_t i = 0; i < this->participant_count_; ++i)
    this->participants_[i]->standby_committing();
#ifdef USE_LOGGER
  // A participant may have logged above; give that line time to leave the UART.
  (void) drain_log_uart();
#endif

#ifdef USE_XR806_WLAN_SLEEP_DIAG
  wlan_sleep_diag::before_standby();
#endif
  HAL_Wakeup_SetEvent(0);
  pm_called = true;
  // '500' is the SDK wakelock-touch deadline, NOT an upper bound on the
  // total call! pm_enter_mode_timeout waits on a PM semaphore indefinitely
  // in this SDK; physical recovery needs independent hardware testing.
  {
    // Time spent asleep is not a main loop stall.
    UnavoidableBlockingScope sleeping;
    result = pm_enter_mode_timeout(PM_MODE_STANDBY, 500);
  }
  event = HAL_Wakeup_GetEvent();
#ifdef USE_WIFI
  // Read now: the driver's recovery task clears the flag again within a moment.
  wlan_failed = wlan_driver_failed();
#endif
#ifdef USE_XR806_WLAN_SLEEP_DIAG
  wlan_sleep_diag::after_wake(result, event);
#endif

abort:
  p.end_commit();
  p.set_scheduler_idle(false);
  p.set_wake_source_ready(false);
  p.request_standby(false);
  if (timer_armed)
    (void) HAL_Wakeup_ClrTimer();
  if (gpio_armed) {
    HAL_Wakeup_ClrIO(static_cast<uint32_t>(wake_io));
    HAL_PRCM_SetWakeupIOxDebounce(static_cast<uint32_t>(wake_io), 0);
    // Do not deinitialize an MCU-owned pin: restore its original mux.
    HAL_GPIO_Init(GPIO_PORT_A, static_cast<GPIO_Pin>(this->wake_pin_), &previous_gpio);
  }

#ifdef USE_WIFI
  if (pm_called && (wlan_failed || wlan_driver_failed())) {
    // The WLAN core hung during standby ("Device cannot wakeup"). The driver's own recovery does not bring it back,
    // and the next request to the driver (from the WLAN component, for example its fallback AP) faults the CPU
    // while the domain is down. With the firmware swap component the core is restarted, otherwise the device.
    // Only after the wake sources are released above: pin settings survive the restart.
    // Bring the power domain back first: with it down, every access to the core blocks the CPU.
    const uint8_t revived = wlan_power::revive_domain();
    ESP_LOGE(TAG, "The WLAN core stopped answering during standby; its power domain %s",
             revived == 0   ? LOG_STR_LITERAL("was up")
             : revived == 1 ? LOG_STR_LITERAL("came up on the wake request")
             : revived == 2 ? LOG_STR_LITERAL("came up after a reset")
                            : LOG_STR_LITERAL("stays down"));
#ifdef USE_XR806_API_KEEPALIVE_OFFLOAD
    const bool recovering = revived != 3 && wlan_fw_recover_after_hang();
#else
    const bool recovering = false;
#endif
    if (!recovering) {
      ESP_LOGE(TAG, "Restarting");
      global_preferences->sync();
      delay(100);  // let the log reach the UART
      arch_restart();
    }
  }
#endif

  if (!pm_called) {
    this->cancel_prepared_(prepared);
    this->state_.finished(millis(), false);
  } else {
    const bool expected = XR806StandbyCoordinatorState::expected_wake(result, event, wake_io, this->stay_connected_);
    this->state_.finished(millis(), expected);
    // Every participant must assess the wake/abort independently.
    // In particular the MCU decides whether to send CMD12/00.
    if (!this->no_uart_)
      p.set_uart_idle(false);
    if (this->external_sync_required_)
      p.set_mcu_synchronized(false);
    if (!this->no_network_)
      p.set_network_idle(false);
    if (!this->no_api_)
      p.set_api_idle(false);
    if (!this->no_ota_)
      p.set_ota_idle(false);
    if (!this->no_mdns_)
      p.set_mdns_idle(false);
    if (!this->no_http_)
      p.set_http_idle(false);
    if (!this->no_mqtt_)
      p.set_mqtt_idle(false);

    XR806StandbyResume resume{};
    resume.event_bitmap = event;
    resume.pm_return = result;
    resume.expected_source = expected;
    resume.wake_timer = (event & XR806StandbyCoordinatorState::WAKE_TIMER) != 0;
    resume.wake_gpio = wake_io >= 0 && (event & (1u << wake_io)) != 0;
    resume.wake_wlan = (event & XR806StandbyCoordinatorState::WAKE_WLAN) != 0;
#ifdef USE_XR806_API_KEEPALIVE_OFFLOAD
    // With the patched WLAN firmware Home Assistant's ping ends the sleep in place of the host timer (see
    // api_keepalive_offload.cpp); the participants treat that wake as the periodic one.
    if (resume.wake_wlan && !resume.wake_timer && keepalive_offload_planned_wake()) {
      resume.wake_timer = true;
      ESP_LOGD(TAG, "Planned wake by the peer's ping");
    }
#endif
    if (resume.wake_timer)
      this->timer_deadline_us_ = 0;
    for (size_t i = 0; i < this->participant_count_; ++i)
      this->participants_[i]->standby_resumed(resume);
    // With the link kept up every received packet ends a standby; keep those wakes out of the INFO log.
    if (expected && this->stay_connected_) {
      ESP_LOGV(TAG, "Standby PM return=%d event=0x%08lx", result, static_cast<unsigned long>(event));
    } else {
      ESP_LOGI(TAG, "Standby PM return=%d event=0x%08lx expected=%d; hardware current not verified", result,
               static_cast<unsigned long>(event), static_cast<int>(expected));
    }
  }

  if (this->state_.disabled()) {
    ESP_LOGE(TAG, "PM permanently disabled after three unsuccessful attempts");
    this->mark_failed();
  }
  this->busy_ = false;
}

}  // namespace esphome::xr806

#endif  // USE_XR806_STANDBY_CONTROLLER

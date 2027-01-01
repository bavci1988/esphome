#include "standby_uart.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT_UART) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include <libretiny.h>

#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.uart");

// Quiet time after the last UART activity before the UART allows standby.
static constexpr uint32_t UART_IDLE_GUARD_MS = 200;

void StandbyUART::setup() {
  standby_policy().set_uart_idle(false);
  const int8_t port = this->uart_->get_hw_serial_number();
  if (port < 0) {
    this->mark_failed(LOG_STR("Standby needs a hardware UART"));
    return;
  }
  this->port_ = port;
  this->lock_ = lt_sleep_lock_create("esphome.uart");
  this->set_busy_();
}

void StandbyUART::set_busy_() {
  // A vote in the policy alone cannot stop a PM path that has already started to suspend.
  if (!this->lock_held_) {
    if (!lt_sleep_lock_acquire(this->lock_)) {
      ESP_LOGE(TAG, "UART PM wakelock refused; standby blocked");
      this->status_set_error();
      return;
    }
    this->lock_held_ = true;
  }
  standby_policy().set_uart_idle(false);
  this->idle_guard_.reset();
}

void StandbyUART::loop() {
  const uint32_t activity = lt_uart_activity(this->port_);
  // The hardware check also counts line errors, so it goes first.
  const bool hardware_idle =
      lt_uart_is_idle(this->port_) && this->uart_->available() == 0 && activity == this->activity_;
  this->activity_ = activity;
  if (!this->idle_guard_.ready(hardware_idle, App.get_loop_component_start_time(), UART_IDLE_GUARD_MS)) {
    if (!hardware_idle || !this->lock_held_)
      this->set_busy_();
    return;
  }
  if (this->lock_held_) {
    if (!lt_sleep_lock_release(this->lock_)) {
      ESP_LOGE(TAG, "UART PM wakelock release failed; standby blocked");
      this->status_set_error();
      return;
    }
    this->lock_held_ = false;
  }
  standby_policy().set_uart_idle(true);
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT_UART && USE_LIBRETINY_POWER_MANAGEMENT

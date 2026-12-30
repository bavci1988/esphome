#include "xr806_wlan_sleep_diag_participant.h"

#if defined(USE_XR806) && defined(USE_LIBRETINY_POWER_MANAGEMENT_WLAN_SLEEP_DIAG)

#include <cinttypes>

#include "esphome/components/libretiny_power_management/standby_policy.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "xr806_wlan_sleep_diag.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "xr806.wlan_diag");

using libretiny_power_management::standby_policy;
using libretiny_power_management::StandbyPolicy;

void XR806WlanSleepDiag::setup() {
  auto *controller = libretiny_power_management::standby_controller();
  if (controller == nullptr || !controller->register_participant(this))
    this->mark_failed(LOG_STR("Cannot register the WLAN sleep diagnostics"));
}

void XR806WlanSleepDiag::loop() {
  if (this->wake_ms_ == 0)
    return;
  const uint32_t now = App.get_loop_component_start_time();
  // The first loop after a wake runs after every participant handled the wake
  this->mark_first_(this->resumed_ms_, now);
  auto &p = standby_policy();
  const uint32_t blockers = p.blockers();
  if ((blockers & StandbyPolicy::MCU_UNSYNCED) == 0)
    this->mark_first_(this->synced_ms_, now);
  if (p.standby_requested()) {
    this->mark_first_(this->requested_ms_, now);
    constexpr uint32_t owned_by_coordinator =
        StandbyPolicy::SCHEDULER_BUSY | StandbyPolicy::WAKE_NOT_READY | StandbyPolicy::NOT_REQUESTED;
    if ((blockers & ~owned_by_coordinator) == 0)
      this->mark_first_(this->idle_ms_, now);
  }
}

bool XR806WlanSleepDiag::prepare_for_standby() {
  this->mark_first_(this->attempt_ms_, millis());
  ++this->attempts_;
  return true;
}

void XR806WlanSleepDiag::standby_committing() {
  this->commit_ms_ = millis();  // the last attempt counts
}

void XR806WlanSleepDiag::standby_last_step() {
  wlan_sleep_diag::before_standby();
  this->suspend_ms_ = millis();
}

void XR806WlanSleepDiag::standby_woke(const libretiny_power_management::StandbyResume &event) {
  const uint32_t woke_ms = millis();
  // Before the keepalive's recovery (registered after this one) and before any participant resumes, as in the old
  // controller: after a hang the core's state is copied first, and the MCU driver is told only afterwards
  wlan_sleep_diag::after_wake(event.refused, event.reason);
  this->log_awake_();
  this->resumed_ms_ = this->synced_ms_ = this->requested_ms_ = this->idle_ms_ = 0;
  this->attempt_ms_ = this->commit_ms_ = this->suspend_ms_ = this->attempts_ = 0;
  this->wake_ms_ = woke_ms;
}

// The steps of the time awake before the standby that just ended, in ms after the wake before it (-1: not reached).
// The keepalive's wait for the WLAN driver follows the last step and is logged by the keepalive ("The suspend
// waited"); the diagnostic lines printed after a wake are part of the time awake.
void XR806WlanSleepDiag::log_awake_() const {
  if (this->wake_ms_ == 0 || this->suspend_ms_ == 0)
    return;  // the first standby after boot
  const uint32_t wake = this->wake_ms_;
  const auto at = [wake](uint32_t mark) { return mark == 0 ? -1 : static_cast<int>(mark - wake); };
  ESP_LOGI(TAG,
           "Awake %d ms before this standby: resumed %d, MCU synced %d, sleep requested %d, services idle %d, "
           "first attempt %d (%" PRIu32 " attempts), last commit %d",
           at(this->suspend_ms_), at(this->resumed_ms_), at(this->synced_ms_), at(this->requested_ms_),
           at(this->idle_ms_), at(this->attempt_ms_), this->attempts_, at(this->commit_ms_));
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT_WLAN_SLEEP_DIAG

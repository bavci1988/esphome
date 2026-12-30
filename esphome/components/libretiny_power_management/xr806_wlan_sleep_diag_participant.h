#pragma once

#include "esphome/core/defines.h"

#if defined(USE_XR806) && defined(USE_LIBRETINY_POWER_MANAGEMENT_WLAN_SLEEP_DIAG)

#include <cstdint>

#include "esphome/components/libretiny_power_management/standby_controller.h"
#include "esphome/core/component.h"

namespace esphome::libretiny_power_management {

/// ha_wifi_fw_keepalive: diagnose_wlan_sleep (XR806). Prints the WLAN core's state around every standby
/// (xr806_wlan_sleep_diag.h) and, from the second standby on, where the time awake before it went. Registers before
/// the WLAN firmware keepalive, so that after a hang of the WLAN core it copies the core's state before the keepalive
/// brings the core back.
class XR806WlanSleepDiag final : public Component, public libretiny_power_management::StandbyParticipant {
 public:
  void setup() override;
  void loop() override;
  // After the controller (DATA), before the WLAN firmware keepalive (DATA - 1)
  float get_setup_priority() const override { return setup_priority::DATA - 0.5f; }

  bool prepare_for_standby() override;
  void standby_committing() override;
  void standby_last_step() override;
  void standby_cancelled() override {}
  void standby_woke(const libretiny_power_management::StandbyResume &event) override;
  void standby_resumed(const libretiny_power_management::StandbyResume & /*event*/) override {}

 protected:
  void log_awake_() const;
  void mark_first_(uint32_t &mark, uint32_t now) const {
    if (this->wake_ms_ != 0 && mark == 0)
      mark = now;
  }

  // millis() of each step after a wake, 0 until it is reached
  uint32_t wake_ms_{0};
  uint32_t resumed_ms_{0};
  uint32_t synced_ms_{0};
  uint32_t requested_ms_{0};
  uint32_t idle_ms_{0};
  uint32_t attempt_ms_{0};
  uint32_t commit_ms_{0};
  uint32_t suspend_ms_{0};
  uint32_t attempts_{0};
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT_WLAN_SLEEP_DIAG

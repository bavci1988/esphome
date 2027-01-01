#pragma once

#include "esphome/core/defines.h"

#if defined(USE_WIFI) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include "esphome/core/component.h"
#include "standby_controller.h"

namespace esphome::libretiny_power_management {

/// Standby owner of the WLAN link.
///
/// Holds a PM wakelock while the station is active, so no other PM path can suspend the
/// radio under ESPHome. With network_suspend enabled it parks the standard wifi component
/// (disable()) once API, mDNS and OTA are idle, and enables it again when standby is
/// cancelled or after resume. With stay_connected it keeps the station associated (the
/// radio stays in its power save mode and received data wakes the chip) and only lets go
/// of the wakelock while the link is up. Without either, it keeps NETWORK_BUSY asserted.
class StandbyWiFi final : public Component, public StandbyParticipant {
 public:
  StandbyWiFi(bool network_suspend, bool stay_connected)
      : network_suspend_(network_suspend), stay_connected_(stay_connected) {}

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void standby_preflight(bool requested) override;
  bool may_quiesce() const override { return this->network_suspend_ || this->stay_connected_; }
  uint32_t owned_services() const override { return StandbyPolicy::NETWORK_BUSY; }
  bool prepare_for_standby() override;
  void standby_cancelled() override { this->resume_(); }
  void standby_resumed(const StandbyResume & /*event*/) override { this->resume_(); }

 protected:
  bool claim_lock_();
  bool release_lock_();
  void restore_network_();
  void resume_();
  void stay_connected_preflight_();

  void *lock_{nullptr};
  bool lock_held_{false};
  const bool network_suspend_;
  const bool stay_connected_;
  bool suspending_{false};
  bool parked_{false};
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_WIFI && USE_LIBRETINY_POWER_MANAGEMENT

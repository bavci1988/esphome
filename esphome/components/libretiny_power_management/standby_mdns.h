#pragma once

#include "esphome/core/defines.h"

#ifdef USE_LIBRETINY_POWER_MANAGEMENT

#include "esphome/core/component.h"
#include "standby_controller.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

/// Standby owner of the mDNS responder.
///
/// The LibreTiny responder runs in the lwIP thread and answers only received queries: with the
/// link kept up a query wakes the chip, and with network_suspend the responder goes down with the
/// link. So it votes idle whenever standby is being prepared. It uses no mDNS code, so it also
/// builds when mdns is configured but disabled.
class StandbyMDNS final : public Component, public StandbyParticipant {
 public:
  void setup() override {
    auto *controller = standby_controller();
    if (controller == nullptr || !controller->register_participant(this)) {
      this->mark_failed(LOG_STR("Cannot register mDNS standby participant"));
      return;
    }
    standby_policy().set_mdns_idle(false);
  }
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void standby_preflight(bool requested) override { standby_policy().set_mdns_idle(requested); }
  uint32_t owned_services() const override { return StandbyPolicy::MDNS_BUSY; }
  bool prepare_for_standby() override { return true; }
  void standby_cancelled() override { standby_policy().set_mdns_idle(false); }
  void standby_resumed(const StandbyResume & /*event*/) override { standby_policy().set_mdns_idle(false); }
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT

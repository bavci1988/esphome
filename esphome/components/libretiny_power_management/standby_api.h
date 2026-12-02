#pragma once

#include "esphome/core/defines.h"

#if defined(USE_API) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include "esphome/core/component.h"
#include "standby_controller.h"

namespace esphome::libretiny_power_management {

/// Standby owner of the Native API, using only the public APIServer interface.
///
/// The API votes idle only while standby is being prepared and no client is
/// connected. A client that connects later flips the vote back to busy, which aborts
/// the attempt; once the WLAN link is parked no new client can arrive. With
/// stay_connected the clients stay connected and the vote is idle while none of
/// them has data to read or write.
class StandbyAPI final : public Component, public StandbyParticipant {
 public:
  void setup() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }
  // Reboot or shutdown is new work: veto PM before any component tears down.
  void on_shutdown() override;

  void standby_preflight(bool requested) override;
  bool may_quiesce() const override;
  uint32_t owned_services() const override { return StandbyPolicy::API_BUSY; }
  bool prepare_for_standby() override;
  void standby_cancelled() override;
  void standby_resumed(const StandbyResume &event) override;

 protected:
  bool clients_idle_() const;

  bool shutting_down_{false};
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_API && USE_LIBRETINY_POWER_MANAGEMENT

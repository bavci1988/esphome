#pragma once

#include "esphome/core/defines.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT) && defined(USE_OTA_STATE_LISTENER)

#include "esphome/components/ota/ota_backend.h"
#include "esphome/core/component.h"
#include "standby_controller.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

/// Standby owner of OTA updates.
///
/// A running update keeps the chip awake, and so does a committed one until the reboot that
/// installs it. Web server uploads share the HTTP listener, so they follow the HTTP vote. The
/// native OTA listener is a socket of its own; it stays open, as the link does (with
/// network: suspend, validation allows only web server updates).
class StandbyOTAGuard final : public Component, public StandbyParticipant, public ota::OTAGlobalStateListener {
 public:
  void setup() override {
    standby_policy().set_ota_idle(false);
    ota::get_global_ota_callback()->add_global_state_listener(this);
    auto *controller = standby_controller();
    if (controller == nullptr || !controller->register_participant(this))
      this->mark_failed(LOG_STR("Cannot register OTA standby participant"));
  }
  void on_ota_global_state(ota::OTAState state, float /*progress*/, uint8_t /*error*/,
                           ota::OTAComponent * /*component*/) override {
    switch (state) {
      case ota::OTA_STARTED:
      case ota::OTA_IN_PROGRESS:
        update_busy_ = true;
        // Ends the request and stops a standby being entered. This may run on the web server's task, so the
        // controller's loop does the rest: may_quiesce() fails, and a chip that sleeps by itself cancels its
        // prepared participants (an ended request would leave them prepared)
        standby_policy().request_standby(false);
        App.wake_loop_any_context();
        break;
      case ota::OTA_COMPLETED:
        committed_ = true;  // The update stays staged until the reboot.
        break;
      case ota::OTA_ABORT:
      case ota::OTA_ERROR:
        update_busy_ = committed_;
        break;
    }
    standby_policy().set_ota_idle(false);
  }
  /// An update is being written or waits for its reboot.
  static bool update_busy() { return update_busy_; }

  uint32_t owned_services() const override { return StandbyPolicy::OTA_BUSY; }
  // The backend takes the update lock in begin(), before a web upload's OTA_STARTED reaches the loop
  bool may_quiesce() const override { return !update_busy_ && !ota::UpdateLock::any_held(); }
  void standby_preflight(bool requested) override {
    standby_policy().set_ota_idle(requested && this->prepare_for_standby());
  }
  bool prepare_for_standby() override {
    return this->may_quiesce() && !(standby_policy().blockers() & StandbyPolicy::HTTP_BUSY);
  }
  void standby_cancelled() override { standby_policy().set_ota_idle(false); }
  void standby_resumed(const StandbyResume & /*event*/) override { standby_policy().set_ota_idle(false); }

 private:
  static inline bool update_busy_{false};
  bool committed_{false};
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT && USE_OTA_STATE_LISTENER

#pragma once

#include "esphome/core/defines.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT_HTTP) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include <atomic>

#include "esphome/core/component.h"
#include "standby_controller.h"

class AsyncWebServer;

namespace esphome::libretiny_power_management {

/// Standby owner of the web server listener and its PM wakelock.
///
/// ESPAsyncWebServer serves its clients on the lwIP thread and cannot report its open
/// connections. With stay_connected the listener stays open: a new request wakes the chip, and
/// the chip stays awake for a fixed time after each request, so a page and its follow-up
/// requests load without a standby in between.
/// Otherwise the listener is closed before standby and the clients get a fixed time to finish.
/// While the captive portal serves the setup access point, the chip stays awake.
class StandbyHTTP final : public Component, public StandbyParticipant {
 public:
  void setup() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  uint32_t owned_services() const override { return StandbyPolicy::HTTP_BUSY; }
  bool may_quiesce() const override;
  void standby_preflight(bool requested) override;
  bool prepare_for_standby() override;
  void standby_cancelled() override { this->restore_(); }
  void standby_resumed(const StandbyResume & /*event*/) override { this->restore_(); }

 protected:
  // web_server's server, which has the request middleware; nullptr with only a captive portal
  AsyncWebServer *tracked_server_{nullptr};

  void track_requests_();

  bool claim_lock_();
  bool release_lock_();
  bool has_captive_portal_() const;
  void restore_();

  void *lock_{nullptr};
  uint32_t parked_ms_{0};
  uint32_t last_request_ms_{0};
  // Set on the lwIP thread by a request, taken by the main loop.
  std::atomic<bool> request_seen_{false};
  bool holding_{false};
  bool lock_held_{false};
  bool parked_{false};
  bool shutting_down_{false};
};

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT_HTTP && USE_LIBRETINY_POWER_MANAGEMENT

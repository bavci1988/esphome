#include "standby_http.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT_HTTP) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include <libretiny.h>

#include "esphome/components/web_server_base/web_server_base.h"
#ifdef USE_CAPTIVE_PORTAL
#include "esphome/components/captive_portal/captive_portal.h"
#endif
#include "esphome/core/application.h"
#include "esphome/core/log.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.http");

// Time for requests already accepted to finish after the listener closed.
static constexpr uint32_t CLIENT_DRAIN_MS = 2000;
// With stay_connected: time awake after a request, for the requests that follow it.
static constexpr uint32_t REQUEST_HOLD_MS = 5000;

bool StandbyHTTP::claim_lock_() {
  if (this->lock_held_)
    return true;
  if (!lt_sleep_lock_acquire(this->lock_))
    return false;
  this->lock_held_ = true;
  return true;
}

bool StandbyHTTP::release_lock_() {
  if (!this->lock_held_)
    return true;
  if (!lt_sleep_lock_release(this->lock_)) {
    ESP_LOGE(TAG, "HTTP PM wakelock release failed");
    return false;
  }
  this->lock_held_ = false;
  return true;
}

bool StandbyHTTP::has_captive_portal_() const {
#ifdef USE_CAPTIVE_PORTAL
  return captive_portal::global_captive_portal != nullptr && captive_portal::global_captive_portal->is_active();
#else
  return false;
#endif
}

void StandbyHTTP::setup() {
  this->lock_ = lt_sleep_lock_create("esphome.http");
  if (!this->claim_lock_()) {
    this->mark_failed(LOG_STR("HTTP PM wakelock unavailable"));
    return;
  }
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->register_participant(this)) {
    this->mark_failed(LOG_STR("HTTP standby participant registration failed"));
    return;
  }
  standby_policy().set_http_idle(false);
  this->track_requests_();
}

void StandbyHTTP::track_requests_() {
#ifdef USE_WEBSERVER
  // Only at setup(): the web server's task reads the middleware list once the listener runs. Only web_server's
  // listener is ours; one that only the captive portal starts is left alone (its active portal vetoes standby),
  // even when the portal already started it during Wi-Fi setup.
  auto *base = web_server_base::global_web_server_base;
  auto *server = base != nullptr ? base->get_server() : nullptr;
  if (server == nullptr)
    return;
  this->tracked_server_ = server;
  // Runs on the lwIP thread for every request, once its headers and body are in. The vote
  // also stops a standby that is being entered right now.
  server->addMiddleware([this](AsyncWebServerRequest * /*request*/, ArMiddlewareNext next) {
    this->request_seen_.store(true, std::memory_order_release);
    standby_policy().set_http_idle(false);
    next();
  });
  // web_server's setup() started the listener earlier; a request it accepted since then counts as seen
  this->request_seen_.store(true, std::memory_order_release);
#endif
}

void StandbyHTTP::dump_config() { ESP_LOGCONFIG(TAG, "Standby HTTP: listener and captive portal guarded"); }

void StandbyHTTP::on_shutdown() {
  this->shutting_down_ = true;
  standby_policy().set_http_idle(false);
  if (auto *controller = standby_controller(); controller != nullptr) {
    controller->request_standby(false);
    controller->request_preflight(false);
  }
}

bool StandbyHTTP::may_quiesce() const {
  // No sleeping while the captive portal serves the setup access point.
  return !this->shutting_down_ && !this->has_captive_portal_();
}

void StandbyHTTP::restore_() {
  // Claim the policy blocker before the listener and the wakelock come back, so a failed
  // restore can never let the device sleep.
  standby_policy().set_http_idle(false);
  if (!this->claim_lock_())
    this->status_set_warning();
  if (!this->parked_)
    return;
  if (this->tracked_server_ != nullptr)
    this->tracked_server_->begin();
  this->parked_ = false;
}

void StandbyHTTP::standby_preflight(bool requested) {
  const uint32_t now = App.get_loop_component_start_time();
  if (this->request_seen_.exchange(false, std::memory_order_acq_rel)) {
    this->holding_ = true;
    this->last_request_ms_ = now;
  }
  if (!requested) {
    this->restore_();
    return;
  }
  if (!this->may_quiesce())
    return;
  auto *server = this->tracked_server_;
  if (server == nullptr) {
    // No listener of our own (captive portal only): nothing to drain
    if (this->release_lock_())
      standby_policy().set_http_idle(true);
    return;
  }
  auto *controller = standby_controller();
  if (this->holding_ && controller != nullptr && controller->stay_connected()) {
    if (now - this->last_request_ms_ < REQUEST_HOLD_MS) {
      this->restore_();
      return;
    }
    this->holding_ = false;
  }
  if (controller == nullptr || !controller->stay_connected()) {
    if (!this->parked_) {
      // Stop new requests; the accepted ones get CLIENT_DRAIN_MS to finish.
      server->end();
      this->parked_ = true;
      this->parked_ms_ = now;
    }
    if (now - this->parked_ms_ < CLIENT_DRAIN_MS)
      return;
  }
  if (this->release_lock_())
    standby_policy().set_http_idle(true);
}

bool StandbyHTTP::prepare_for_standby() {
  if (this->lock_held_ || !this->may_quiesce())
    return false;
  if (this->tracked_server_ == nullptr)
    return true;  // No listener of our own; an active captive portal fails may_quiesce()
  auto *controller = standby_controller();
  return this->parked_ || (controller != nullptr && controller->stay_connected());
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT_HTTP && USE_LIBRETINY_POWER_MANAGEMENT

#include "standby_wifi.h"

#if defined(USE_WIFI) && defined(USE_LIBRETINY_POWER_MANAGEMENT)

#include <WiFi.h>
#include <libretiny.h>

#include "esphome/components/wifi/wifi_component.h"
#include "esphome/core/log.h"
#include "standby_policy.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.wifi");

void StandbyWiFi::setup() {
  this->lock_ = lt_sleep_lock_create("esphome.wlan");
  if (!this->claim_lock_()) {
    this->mark_failed(LOG_STR("Cannot acquire WLAN PM wakelock"));
    return;
  }
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->register_participant(this)) {
    this->mark_failed(LOG_STR("Cannot register WLAN standby participant"));
    return;
  }
  standby_policy().set_network_idle(false);
}

void StandbyWiFi::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Standby WLAN:\n"
                "  Network suspend: %s\n"
                "  Stay connected: %s",
                YESNO(this->network_suspend_), YESNO(this->stay_connected_));
}

bool StandbyWiFi::claim_lock_() {
  if (this->lock_held_)
    return true;
  if (!lt_sleep_lock_acquire(this->lock_))
    return false;
  this->lock_held_ = true;
  return true;
}

bool StandbyWiFi::release_lock_() {
  if (!this->lock_held_)
    return true;
  if (!lt_sleep_lock_release(this->lock_)) {
    ESP_LOGE(TAG, "WLAN PM wakelock release failed; standby refused");
    return false;
  }
  this->lock_held_ = false;
  return true;
}

void StandbyWiFi::restore_network_() {
  if (!this->suspending_ && !this->parked_)
    return;
  auto &policy = standby_policy();
  policy.set_network_idle(false);  // Claim the CPU before Wi-Fi work resumes.
  policy.set_network_quiescing(false);
  if (!this->claim_lock_()) {
    ESP_LOGE(TAG, "Cannot reacquire WLAN PM wakelock; recovery blocked");
    this->status_set_error();
    return;
  }
  const bool ours = this->suspending_;
  this->suspending_ = false;
  this->parked_ = false;
  // Only a radio this participant turned off comes back; one that was off before stays off
  if (ours)
    wifi::global_wifi_component->enable();
}

void StandbyWiFi::resume_() {
  if (!this->stay_connected_) {
    this->restore_network_();
    return;
  }
  // Busy before the wakelock comes back, so no other path sees an idle link it is about to use.
  standby_policy().set_network_idle(false);
  if (!this->claim_lock_()) {
    ESP_LOGE(TAG, "Cannot reacquire WLAN PM wakelock");
    this->status_set_error();
  }
}

void StandbyWiFi::stay_connected_preflight_() {
  auto &policy = standby_policy();
  // Only a connected station can be woken by its access point; scanning, connecting and the
  // setup access point keep the CPU awake.
  if (!wifi::global_wifi_component->is_connected() || (WiFi.getMode() & WIFI_MODE_AP) != 0) {
    policy.set_network_idle(false);
    if (!this->claim_lock_())
      this->status_set_error();
    return;
  }
  if (this->release_lock_())
    policy.set_network_idle(true);
}

void StandbyWiFi::standby_preflight(bool requested) {
  if (!requested) {
    this->resume_();
    return;
  }
  if (this->stay_connected_) {
    this->stay_connected_preflight_();
    return;
  }
  if (!this->network_suspend_)
    return;  // Without network_suspend NETWORK_BUSY stays asserted.
  if (this->parked_) {
    // An automation enabled Wi-Fi again while it was parked: the link is in use, so the idle vote goes
    if (!wifi::global_wifi_component->is_disabled()) {
      this->suspending_ = false;  // Not ours to enable again
      this->restore_network_();
    }
    return;
  }
  auto &policy = standby_policy();
  constexpr uint32_t other_services = StandbyPolicy::API_BUSY | StandbyPolicy::OTA_BUSY | StandbyPolicy::MDNS_BUSY |
                                      StandbyPolicy::HTTP_BUSY | StandbyPolicy::MQTT_BUSY;
  if ((policy.blockers() & other_services) != 0)
    return;  // Never take Wi-Fi down while API, mDNS, OTA, HTTP or MQTT still own sockets.
  if (!this->suspending_ && !wifi::global_wifi_component->is_disabled()) {
    policy.set_network_quiescing(true);  // Declare the intentional link teardown first.
    wifi::global_wifi_component->disable();
    this->suspending_ = true;
  }
  if (WiFi.isConnected())
    return;  // The driver has not finished the teardown yet.
  if (!this->release_lock_())
    return;
  this->parked_ = true;
  policy.set_network_idle(true);
}

bool StandbyWiFi::prepare_for_standby() {
  if (this->stay_connected_)
    return !this->lock_held_ && wifi::global_wifi_component->is_connected();
  return this->network_suspend_ && this->parked_ && !this->lock_held_ && wifi::global_wifi_component->is_disabled();
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_WIFI && USE_LIBRETINY_POWER_MANAGEMENT

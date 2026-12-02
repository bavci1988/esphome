#include "xr806_wlan_fw_swap.h"

#if defined(USE_XR806) && defined(USE_LIBRETINY_POWER_MANAGEMENT_WIFI_KEEPALIVE)

#include <cinttypes>
#include <cstring>

#include "esphome/components/wifi/wifi_component.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "esphome/core/log.h"

#include <xr806_wlan_keepalive.h>

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.xr806_wlan_fw");

static constexpr uint32_t SWAP_AFTER_MS = 60000;
static constexpr uint32_t VERIFY_MS = 120000;
static constexpr uint32_t RESTART_DELAY_MS = 500;
// With load_at_boot: after this many starts in a row without a confirmed connection on the patched firmware, the
// stock one is used until the next firmware update.
static constexpr uint8_t BOOT_ATTEMPTS = 3;
// After a hang the driver's own recovery task runs for a moment; requests to the driver in that window fault the CPU.
static constexpr uint32_t RECOVERY_DELAY_MS = 3000;
// A second hang this soon after a restart of the core: the device restarts instead.
static constexpr uint32_t RECOVERY_REPEAT_MS = 10 * 60 * 1000;

static bool patched_active = false;
static XR806WlanFirmwareSwap *instance = nullptr;

bool wlan_fw_patched_active() { return patched_active; }

bool wlan_fw_recover_after_hang() { return instance != nullptr && instance->request_recovery(); }

bool XR806WlanFirmwareSwap::request_recovery() {
  auto *wifi = wifi::global_wifi_component;
  const uint32_t now = millis();
  if (wifi == nullptr || this->recovering_ ||
      (this->recovered_ms_ != 0 && now - this->recovered_ms_ < RECOVERY_REPEAT_MS))
    return false;
  this->restart_patched_ = patched_active || this->phase_ == Phase::VERIFY || this->phase_ == Phase::RESTART;
  ESP_LOGW(TAG, "Restarting the WLAN core with the %s firmware after it hung in standby",
           this->restart_patched_ ? LOG_STR_LITERAL("patched") : LOG_STR_LITERAL("stock"));
  patched_active = false;
  this->recovering_ = true;
  this->recovered_ms_ = now;
  wifi->disable();
  this->phase_ = Phase::RESTART;
  this->since_ms_ = now;
  this->enable_loop();
  return true;
}

void XR806WlanFirmwareSwap::setup() {
  instance = this;
#ifdef USE_LIBRETINY_POWER_MANAGEMENT_WIFI_FW_AT_BOOT
  // Counts starts on the patched firmware; a confirmed connection resets it. Keyed by the build, so an update
  // tries the patched firmware again.
  this->attempts_pref_ =
      global_preferences->make_preference<uint8_t>(fnv1_hash("xr806_wlan_fw") ^ App.get_config_hash());
  uint8_t attempts = 0;
  this->attempts_pref_.load(&attempts);
  if (attempts >= BOOT_ATTEMPTS) {
    ESP_LOGW(TAG, "Patched WLAN firmware failed %u starts in a row; stock firmware until the next update", attempts);
    this->phase_ = Phase::FALLBACK;
    return;
  }
  ESP_LOGI(TAG, "Patched WLAN firmware served at boot (%" PRIu32 " bytes), start %u of %u",
           xr806_wlan_fw_served_bytes(), attempts + 1, BOOT_ATTEMPTS);
  ++attempts;
  this->attempts_pref_.save(&attempts);
  global_preferences->sync();
  this->phase_ = Phase::VERIFY;
#endif
}

void XR806WlanFirmwareSwap::fall_back_(wifi::WiFiComponent *wifi) {
  wifi->disable();
  this->restart_wlan_(false);
  wifi->enable();
  this->phase_ = Phase::STOCK;
}

void XR806WlanFirmwareSwap::dump_config() {
#ifdef USE_LIBRETINY_POWER_MANAGEMENT_WIFI_FW_AT_BOOT
  ESP_LOGCONFIG(TAG, "XR806 WLAN firmware: patched keepalive firmware (%u bytes) loaded at boot",
                static_cast<unsigned>(xr806_wlan_fw_patched_size()));
#else
  ESP_LOGCONFIG(TAG,
                "XR806 WLAN firmware: patched keepalive firmware (%u bytes) %" PRIu32 " s after the station connected",
                static_cast<unsigned>(xr806_wlan_fw_patched_size()), SWAP_AFTER_MS / 1000);
#endif
}

void XR806WlanFirmwareSwap::restart_wlan_(bool patched) {
  xr806_wlan_fw_serve_patched(patched);
  xr806_wlan_restart();
  ESP_LOGI(TAG, "WLAN core restarted with the %s firmware (%" PRIu32 " patched bytes served)",
           patched ? LOG_STR_LITERAL("patched") : LOG_STR_LITERAL("stock"), xr806_wlan_fw_served_bytes());
}

void XR806WlanFirmwareSwap::loop() {
  auto *wifi = wifi::global_wifi_component;
  const uint32_t now = App.get_loop_component_start_time();
  const bool connected = wifi != nullptr && wifi->is_connected();
  switch (this->phase_) {
    case Phase::WAIT:
      if (!connected) {
        this->since_ms_ = 0;
        return;
      }
      if (this->since_ms_ == 0) {
        this->since_ms_ = now;
        ESP_LOGI(TAG, "Patched WLAN firmware in %" PRIu32 " s", SWAP_AFTER_MS / 1000);
        return;
      }
      if (now - this->since_ms_ < SWAP_AFTER_MS)
        return;
      ESP_LOGI(TAG, "Loading the patched WLAN firmware");
      wifi->disable();
      this->phase_ = Phase::RESTART;
      this->since_ms_ = now;
      return;
    case Phase::RESTART:
      if (now - this->since_ms_ < (this->recovering_ ? RECOVERY_DELAY_MS : RESTART_DELAY_MS))
        return;
      this->restart_wlan_(this->restart_patched_);
      wifi->enable();
      this->phase_ = Phase::VERIFY;
      this->since_ms_ = now;
      return;
    case Phase::VERIFY:
      if (this->since_ms_ == 0)
        this->since_ms_ = now;
      if (connected) {
        if (this->recovering_) {
          this->recovering_ = false;
          ESP_LOGI(TAG, "Station connected again after the WLAN core restart");
          if (!this->restart_patched_) {
            this->phase_ = Phase::STOCK;
            return;
          }
        }
        if (xr806_wlan_fw_patched_running()) {
          patched_active = true;
          ESP_LOGI(TAG, "Station connected; the WLAN core runs the patched firmware");
#ifdef USE_LIBRETINY_POWER_MANAGEMENT_WIFI_FW_AT_BOOT
          uint8_t attempts = 0;
          this->attempts_pref_.save(&attempts);
          global_preferences->sync();
#endif
          this->phase_ = Phase::ACTIVE;
          return;
        }
        ESP_LOGW(TAG, "The WLAN core does not run the patched code; stock firmware until the next boot");
        this->fall_back_(wifi);
        return;
      }
      if (now - this->since_ms_ < VERIFY_MS)
        return;
      if (this->recovering_) {
        ESP_LOGE(TAG, "No connection after the WLAN core restart; restarting");
        global_preferences->sync();
        delay(100);  // let the log reach the UART
        arch_restart();
      }
      ESP_LOGW(TAG, "No connection with the patched WLAN firmware; back to the stock firmware until the next boot");
      this->fall_back_(wifi);
      return;
    case Phase::FALLBACK:
      if (wifi == nullptr)
        return;
      this->fall_back_(wifi);
      return;
    case Phase::ACTIVE:
    case Phase::STOCK:
      this->disable_loop();
      return;
  }
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_XR806 && USE_LIBRETINY_POWER_MANAGEMENT_WIFI_KEEPALIVE

#pragma once

#include "esphome/core/defines.h"

#if defined(USE_XR806) && defined(USE_API) && defined(USE_LIBRETINY_POWER_MANAGEMENT) && \
    defined(USE_LIBRETINY_POWER_MANAGEMENT_WIFI_KEEPALIVE)

#include <cstdint>

#include "esphome/core/component.h"
#include "standby_api.h"
#include "standby_controller.h"

namespace esphome::api {
class APIConnection;
}  // namespace esphome::api

namespace esphome::libretiny_power_management {

/// Keepalive by the changed WLAN firmware (ha_wifi_fw_keepalive, XR806): while the chip sleeps, the WLAN core sends
/// pre-encrypted PingResponse frames on the API connection, so Home Assistant does not ping and wake it.
///
/// Before the sleep the API encrypts a list of frames as usual; LibreTiny's write capture keeps them, and they go to
/// the firmware's keepalive with lwIP's sequence numbers. The firmware sends frame k after Home Assistant
/// acknowledged k frames, one per period. After the wake the frames the firmware sent move lwIP's sequence numbers,
/// and the others are sent, so the Noise counters of both sides match again; a frame still unacknowledged is sent
/// again by the host. Anything unexpected closes the connection.
///
/// As a participant it registers before the other network participants, so after a hang of the WLAN core in standby
/// it brings the core back before they use the driver.
class XR806WiFiKeepalive final : public Component, public StandbyParticipant, public APIConnectionOffload {
 public:
  XR806WiFiKeepalive(StandbyAPI *api, uint8_t period_s, bool host_sleep)
      : api_(api), period_s_(period_s), host_sleep_(host_sleep) {}

  void setup() override;
  void dump_config() override;
  // After the controller (DATA), before the network participants
  float get_setup_priority() const override { return setup_priority::DATA - 1.0f; }

  // APIConnectionOffload
  bool ready_for_standby() override;
  void arm(uint32_t timer_left_ms) override;
  void disarm(const StandbyResume *event) override;

  // StandbyParticipant
  bool prepare_for_standby() override { return true; }
  void standby_last_step() override;
  bool planned_wake() override;
  uint32_t wake_timer_ms(uint32_t timer_left_ms) override;
  void standby_cancelled() override {}
  void standby_woke(const StandbyResume &event) override;
  void standby_resumed(const StandbyResume &event) override {}

 protected:
  bool driver_may_suspend_(uint32_t now);
  bool capture_frames_(api::APIConnection *client, uint32_t max_frames);
  bool start_firmware_();
  /// False when the connection was closed because the frames could not be sent.
  bool send_unsent_(uint32_t from);
  void await_peer_message_();
  void close_(const char *reason);

  StandbyAPI *api_;
  api::APIConnection *client_{nullptr};
  const uint8_t *frames_{nullptr};
  int fd_{-1};
  uint32_t armed_ms_{0};
  uint32_t burst_ms_{0};
  uint32_t stay_awake_asked_ms_{0};
  uint32_t snd_nxt_{0};
  uint32_t rcv_nxt_{0};
  uint32_t list_ms_{0};
  uint16_t frame_len_{0};
  uint16_t stay_awake_waited_ms_{0};
  uint16_t last_step_waited_ms_{0};
  uint8_t frame_count_{0};
  uint8_t wake_frames_{0};
  // Frames the firmware sends in the sleep wake_timer_ms() planned; 0: not planned, arm() does nothing
  uint8_t planned_frames_{0};
  const uint8_t period_s_;
  const bool host_sleep_;
  bool armed_{false};
};

}  // namespace esphome::libretiny_power_management

#endif

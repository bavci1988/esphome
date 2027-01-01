#include "xr806_wifi_keepalive.h"

#if defined(USE_XR806) && defined(USE_API) && defined(USE_LIBRETINY_POWER_MANAGEMENT) && \
    defined(USE_LIBRETINY_POWER_MANAGEMENT_WIFI_KEEPALIVE)

#include <algorithm>
#include <cerrno>
#include <cinttypes>

#include <xr806_wlan_keepalive.h>

#include "esphome/components/api/api_server.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"
#include "xr806_wlan_fw_swap.h"

#include "lwip/sockets.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.xr806_keepalive");

static constexpr uint32_t ACK_WAIT_MS = 500;
// Home Assistant pings when it received nothing for 20 s. The first firmware frame goes out one period after
// arming, so the time since the last write plus one period must stay below this.
static constexpr uint32_t PEER_PING_LIMIT_MS = 17000;
// Home Assistant checks at this interval whether it received anything and pings if not (aioesphomeapi keepalive),
// so its ping comes one to two intervals after the last frame.
static constexpr uint32_t PEER_IDLE_PING_MS = 20000;
// The period's deadline is a few milliseconds older than the plan; without this slack a full period of exactly
// wake_after would lose its last frame (22 instead of 23 frames at 270 s and 10 s, about 4 % more wakes).
static constexpr uint32_t PERIOD_SLACK_MS = 1000;
// Frames the firmware sends in one sleep at most: its list holds 30 encrypted PingResponses
// (XR806_KEEPALIVE_FRAME_BYTES) and one stays with the host to answer the ping (HA_KEEPALIVE_MAX_FRAMES in
// power_management.py)
static constexpr uint32_t HA_KEEPALIVE_MAX_FRAMES = 29;
// The WLAN driver refused to suspend right after the host sent many held frames; wait this long after such a burst.
static constexpr uint32_t SETTLE_MS = 2000;
// How long one standby attempt waits for the driver's stay-awake timer, which runs for about 350 ms here. Right after a
// roam scan it ran for about 2 s; going ahead earlier failed every time (8 of 8 on the TRV16): the driver refused the
// suspend, and each refusal cost about 1 s awake and the held frames sent again by the host.
static constexpr uint16_t STAY_AWAKE_WAIT_MS = 2000;
// A wait belongs to an earlier standby attempt when nothing asked for this long.
static constexpr uint32_t STAY_AWAKE_ATTEMPT_GAP_MS = 2000;
// The last step before the sleep waits at most this long for the timer; broadcasts at every DTIM keep it running.
static constexpr uint16_t LAST_STEP_WAIT_MS = 400;
static constexpr uint16_t LAST_STEP_POLL_MS = 10;
// lwIP holds the small ping back (Nagle) until the frames sent before it are acknowledged.
static constexpr uint32_t PEER_ANSWER_WAIT_MS = 1000;
// How long the held frames may wait for room in lwIP's send buffer.
static constexpr uint32_t HELD_FRAMES_WAIT_MS = 1000;

void XR806WiFiKeepalive::setup() {
#ifndef USE_API_NOISE
  this->mark_failed(LOG_STR("The keepalive needs api with an encryption key"));
  return;
#endif
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->register_participant(this)) {
    this->mark_failed(LOG_STR("Cannot register the WLAN firmware keepalive"));
    return;
  }
  // Only a keepalive that runs takes the connection over; a failed one leaves the API alone.
  this->api_->set_offload(this);
}

void XR806WiFiKeepalive::dump_config() {
  ESP_LOGCONFIG(TAG,
                "XR806 WLAN firmware keepalive:\n"
                "  Ping interval: %u s\n"
                "  Host sleep: %s",
                this->period_s_, YESNO(this->host_sleep_));
}

static api::APIConnection *single_client() {
  api::APIConnection *client = nullptr;
  size_t count = 0;
  for (const auto &conn : api::global_api_server->active_clients()) {
    client = conn.get();
    ++count;
  }
  return count == 1 && client->is_authenticated() ? client : nullptr;
}

bool XR806WiFiKeepalive::capture_frames_(api::APIConnection *client, uint32_t max_frames) {
  xr806_tcp_capture_begin();
  uint8_t count = 0;
  uint16_t len = 0;
  while (true) {
    const uint16_t before = xr806_tcp_capture_len();
    if (!client->send_message(api::PingResponse{}) || xr806_tcp_capture_overflow())
      break;
    const uint16_t written = xr806_tcp_capture_len() - before;
    if (written == 0 || (len != 0 && written != len))
      break;
    len = written;
    ++count;
    if (count == XR806_KEEPALIVE_FRAME_BYTES / len || count >= max_frames)
      break;
  }
  uint16_t total = 0;
  this->frames_ = xr806_tcp_capture_end(&this->fd_, &total);
  this->frame_len_ = len;
  this->frame_count_ = count;
  // A Noise frame starts with indicator 1; a plaintext connection cannot be offloaded. A write of another length
  // than the frames stays in the capture with its nonce used, so the capture holds nothing else.
  return this->frames_ != nullptr && count != 0 && this->frames_[0] == 0x01 && total == count * len;
}

bool XR806WiFiKeepalive::start_firmware_() {
  xr806_offload_tcp tcp{};
  int read = xr806_offload_read_tcp(this->fd_, &tcp);
  // A message the API sent just before the sleep may still wait for Home Assistant's acknowledgement (a delayed ACK
  // takes up to about 200 ms). The firmware can only take over a connection with nothing unacknowledged; giving up
  // here would cost the captured frames and a sleep without the keepalive, so wait for the ACK as disarm() does.
  const uint32_t wait_start = millis();
  while (read == 0 && !tcp.established && millis() - wait_start < ACK_WAIT_MS) {
    delay(10);  // NOLINT: bounded; the tcpip thread processes the ACK meanwhile
    read = xr806_offload_read_tcp(this->fd_, &tcp);
  }
  const uint32_t waited_ms = millis() - wait_start;
  if (read != 0 || !tcp.established) {
    ESP_LOGW(TAG, "Not armed: TCP state %d, established %u after %" PRIu32 " ms", read,
             static_cast<unsigned>(tcp.established), waited_ms);
    return false;
  }
  if (waited_ms >= 10)
    ESP_LOGD(TAG, "Waited %" PRIu32 " ms for Home Assistant to acknowledge the last message", waited_ms);
  this->snd_nxt_ = tcp.snd_nxt;
  this->rcv_nxt_ = tcp.rcv_nxt;
  if (!xr806_keepalive_start(&tcp, this->frames_, this->frame_len_, this->frame_count_, this->period_s_,
                             this->wake_frames_, this->host_sleep_, this->list_ms_))
    return false;
  ESP_LOGI(TAG, "Armed: %u frames of %u bytes every %u s, %u.%u.%u.%u:%u -> %u.%u.%u.%u:%u, seq %08" PRIX32,
           this->frame_count_, this->frame_len_, this->period_s_, tcp.local_ip[0], tcp.local_ip[1], tcp.local_ip[2],
           tcp.local_ip[3], tcp.local_port, tcp.remote_ip[0], tcp.remote_ip[1], tcp.remote_ip[2], tcp.remote_ip[3],
           tcp.remote_port, tcp.snd_nxt);
  return true;
}

// The held frames lie back to back in the capture, so they go out in one write. Written one by one, each became a
// segment of its own, and after a wake soon after arming (none sent by the firmware, 24 held) lwIP's queue of
// unacknowledged segments (17 on LibreTiny) filled up before Home Assistant acknowledged the first ones.
bool XR806WiFiKeepalive::send_unsent_(uint32_t from) {
  if (from >= this->frame_count_)
    return true;
  const uint8_t *data = xr806_tcp_captured() + from * this->frame_len_;
  size_t left = (this->frame_count_ - from) * this->frame_len_;
  const uint32_t start = millis();
  while (left != 0) {
    const ssize_t written = xr806_tcp_write(this->fd_, data, left);
    if (written > 0) {
      data += written;
      left -= static_cast<size_t>(written);
      continue;
    }
    // A full send buffer empties as Home Assistant acknowledges; the rest of a frame must still follow.
    const int error = errno;
    if (written < 0 && (error == EAGAIN || error == EWOULDBLOCK) && millis() - start < HELD_FRAMES_WAIT_MS) {
      delay(10);  // NOLINT: bounded, right after a wake, before the API reads the socket again
      continue;
    }
    ESP_LOGW(TAG, "Sending the held frames stopped with %u bytes left (errno %d)", static_cast<unsigned>(left),
             written < 0 ? error : 0);
    this->close_("sending a held frame failed");
    return false;
  }
  return true;
}

// Home Assistant sent no API message while the firmware kept the connection alive, only TCP ACKs. The API would
// then send its own ping and, once the time since the last received message passed its disconnect limit, drop the
// connection in the next loop before the answer arrives. A ping sent here gets its answer into the socket before the
// API's next read, which comes before its keepalive check.
void XR806WiFiKeepalive::await_peer_message_() {
  if (!this->client_->send_message(api::PingRequest{}))
    return;
  const uint32_t start = millis();
  while (millis() - start < PEER_ANSWER_WAIT_MS) {
    int pending = 0;
    if (lwip_ioctl(this->fd_, FIONREAD, &pending) != 0 || pending > 0)
      return;
    delay(5);  // NOLINT: bounded, see above
  }
  ESP_LOGD(TAG, "No answer to the ping within %" PRIu32 " ms", PEER_ANSWER_WAIT_MS);
}

void XR806WiFiKeepalive::close_(const char *reason) {
  ESP_LOGW(TAG, "Closing the API connection: %s", reason);
  for (const auto &conn : api::global_api_server->active_clients()) {
    if (conn.get() == this->client_)
      this->client_->on_fatal_error();
  }
}

bool XR806WiFiKeepalive::planned_wake() {
  return this->armed_ && this->client_ != nullptr && xr806_keepalive_wake_planned();
}

void XR806WiFiKeepalive::standby_last_step() {
  // A suspend that the WLAN driver refuses costs seconds awake. Handing the connection to the firmware takes long
  // enough for the driver's stay-awake timer to start again, so this waits last. Logged by disarm() after the wake:
  // a line written here would be cut off by the suspend.
  this->last_step_waited_ms_ = 0;
  if (xr806_wlan_unusable())
    return;
  while (this->last_step_waited_ms_ < LAST_STEP_WAIT_MS && xr806_wlan_driver_stay_awake()) {
    delay(LAST_STEP_POLL_MS);  // NOLINT: bounded, the chip sleeps right after
    this->last_step_waited_ms_ += LAST_STEP_POLL_MS;
  }
}

void XR806WiFiKeepalive::standby_woke(const StandbyResume &event) {
  // Before any participant uses the WLAN again, and before the MCU driver is told. Also after a refused sleep: the SDK
  // may refuse after the WLAN was already suspended.
  if (!xr806_wlan_driver_failed())
    return;
  // The WLAN core hung during standby ("Device cannot wakeup"). The driver's own recovery does not bring it back, and
  // the next request to the driver faults the CPU while the domain is down. Bring the power domain back first, then
  // restart the core with its firmware; if that is not possible, restart the device.
  const uint8_t revived = xr806_wlan_revive_domain();
  ESP_LOGE(TAG, "The WLAN core stopped answering during standby; its power domain %s",
           revived == 0   ? LOG_STR_LITERAL("was up")
           : revived == 1 ? LOG_STR_LITERAL("came up on the wake request")
           : revived == 2 ? LOG_STR_LITERAL("came up after a reset")
                          : LOG_STR_LITERAL("stays down"));
  if (revived == 3 || !wlan_fw_recover_after_hang()) {
    ESP_LOGE(TAG, "Restarting");
    global_preferences->sync();
    delay(100);  // NOLINT: let the log reach the UART before the restart
    arch_restart();
  }
}

bool XR806WiFiKeepalive::ready_for_standby() {
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->stay_connected() || !wlan_fw_patched_active())
    return true;
  const uint32_t now = millis();
  if (now - this->burst_ms_ < SETTLE_MS)
    return false;
  auto *client = single_client();
  if (client == nullptr)
    return true;
  const uint32_t last_write_ms = xr806_tcp_last_write_ms();
  if (now - last_write_ms + this->period_s_ * 1000U <= PEER_PING_LIMIT_MS)
    return this->driver_may_suspend_(now);
  // Home Assistant would ping before the first firmware frame; restart its timer and try again shortly.
  ESP_LOGD(TAG, "Standby waits: %" PRIu32 " ms since the last write, sending a ping response first",
           now - last_write_ms);
  if (!client->send_message(api::PingResponse{}))
    return true;
  this->burst_ms_ = now;
  return false;
}

bool XR806WiFiKeepalive::driver_may_suspend_(uint32_t now) {
  const uint32_t since_asked = now - this->stay_awake_asked_ms_;
  this->stay_awake_asked_ms_ = now;
  if (since_asked >= STAY_AWAKE_ATTEMPT_GAP_MS)
    this->stay_awake_waited_ms_ = 0;
  // One standby attempt waits STAY_AWAKE_WAIT_MS in all, whatever the coordinator's quiet time is: a network with
  // broadcasts at every DTIM keeps the timer running. disarm() starts the next attempt.
  if (this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS || xr806_wlan_unusable() || !xr806_wlan_driver_stay_awake())
    return true;
  const uint32_t waited = this->stay_awake_waited_ms_ + (since_asked < STAY_AWAKE_ATTEMPT_GAP_MS ? since_asked : 0);
  this->stay_awake_waited_ms_ = static_cast<uint16_t>(std::min<uint32_t>(waited, STAY_AWAKE_WAIT_MS));
  return this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS;
}

// Plans the sleep before the controller sets its wake timer (StandbyParticipant::wake_timer_ms()). The timer must be
// decided here and not in arm(): the chip's sleep arms its own timer again after commit, so a timer set in arm() would
// be replaced.
uint32_t XR806WiFiKeepalive::wake_timer_ms(uint32_t timer_left_ms) {
  this->planned_frames_ = 0;
  auto *controller = standby_controller();
  if (controller == nullptr || !controller->stay_connected() || xr806_wlan_unusable())
    return 0;
  if (!wlan_fw_patched_active()) {
    ESP_LOGD(TAG, "Not armed: the patched WLAN firmware is not running yet");
    return 0;
  }
  if (single_client() == nullptr)
    return 0;
  // The ping response that restarted Home Assistant's idle timer may lie a whole quiet time back. Armed this late,
  // Home Assistant would ping before the first firmware frame; the chip then sleeps without the keepalive.
  const uint32_t period_ms = this->period_s_ * 1000U;
  const uint32_t since_write_ms = millis() - xr806_tcp_last_write_ms();
  if (since_write_ms + period_ms > PEER_PING_LIMIT_MS) {
    ESP_LOGD(TAG, "Not armed: %" PRIu32 " ms since the last write", since_write_ms);
    return 0;
  }
  // Neither the host's own timer nor a wake reported by the firmware may end the sleep: both occasionally left the
  // WLAN core unable to answer (driver: "Device cannot wakeup"). Data from Home Assistant never did. So the firmware
  // sends W frames and stops; Home Assistant pings one to two PEER_IDLE_PING_MS after the last one, and that ping
  // wakes the host. Every frame takes a Noise nonce and the host sends those the firmware did not; one spare frame
  // answers the ping right after the wake.
  // W is planned on the time left until the period's deadline, so the planned wake comes at most about 30 s before it.
  // A short time left still gets one frame: the sleep then ends by Home Assistant's ping up to about 50 s after it,
  // which is safer than a wake by the timer.
  const uint32_t awake_ms = timer_left_ms > 2 * PEER_IDLE_PING_MS ? timer_left_ms - (2 * PEER_IDLE_PING_MS) : 0;
  this->planned_frames_ = static_cast<uint8_t>(
      std::min<uint32_t>(HA_KEEPALIVE_MAX_FRAMES, std::max<uint32_t>(1, (awake_ms + PERIOD_SLACK_MS) / period_ms)));
  // Backup for a peer that does not ping: after its ping is due (one to two PEER_IDLE_PING_MS after the last frame)
  // and before it gives up (90 s). It must lie well behind that ping; a timer only just behind it would end the sleep
  // whenever a frame needed a retransmission or Home Assistant's ping came late, and a timer wake is what left the
  // WLAN core hung. The timer is not cut to the period's deadline for the same reason.
  return (static_cast<uint32_t>(this->planned_frames_) * period_ms) + (3 * PEER_IDLE_PING_MS);
}

void XR806WiFiKeepalive::arm(uint32_t timer_ms) {
  this->client_ = nullptr;
  this->armed_ = false;
  // wake_timer_ms() planned this sleep, and the controller set the chip's timer from it
  const uint32_t wake_frames = this->planned_frames_;
  this->planned_frames_ = 0;
  if (wake_frames == 0 || xr806_wlan_unusable())
    return;
  api::APIConnection *client = single_client();
  if (client == nullptr)
    return;
  if (!this->capture_frames_(client, wake_frames + 1)) {
    if (this->frame_count_ == 0 && xr806_tcp_capture_len() == 0)
      return;  // Nothing reached the socket, so no nonce was used.
    this->client_ = client;
    this->close_("could not capture the keepalive frames");
    this->client_ = nullptr;
    return;
  }
  this->client_ = client;
  // The chip's wake timer, as wake_timer_ms() returned it
  this->list_ms_ = timer_ms;
  this->armed_ms_ = millis();
  if (this->stay_awake_waited_ms_ != 0) {
    ESP_LOGD(
        TAG, "Standby waited %u ms for the WLAN driver's stay-awake timer%s", this->stay_awake_waited_ms_,
        this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS ? LOG_STR_LITERAL(" and went ahead") : LOG_STR_LITERAL(""));
  }
  this->wake_frames_ =
      static_cast<uint8_t>(std::min<uint32_t>(wake_frames, this->frame_count_ > 1 ? this->frame_count_ - 1 : 1));
  if (!this->start_firmware_()) {
    // The frames hold Noise nonces: send them now so both sides stay in step.
    ESP_LOGW(TAG, "Firmware refused the keepalive configuration");
    // A failed send closes the connection itself; nothing is armed either way.
    if (xr806_keepalive_stop()) {
      (void) this->send_unsent_(0);
    } else {
      this->close_("could not stop the firmware keepalive");
    }
    this->burst_ms_ = millis();
    this->client_ = nullptr;
    return;
  }
  this->armed_ = true;
  ESP_LOGD(TAG,
           "Armed details: seq %08" PRIX32 " ack %08" PRIX32 ", firmware stops after frame %u, backup timer %" PRIu32
           " ms",
           this->snd_nxt_, this->rcv_nxt_, this->wake_frames_, this->list_ms_);
}

void XR806WiFiKeepalive::disarm(const StandbyResume *event) {
  if (this->last_step_waited_ms_ != 0) {
    ESP_LOGD(TAG, "The suspend waited %u ms for the WLAN driver's stay-awake timer", this->last_step_waited_ms_);
    this->last_step_waited_ms_ = 0;
  }
  this->stay_awake_waited_ms_ = 0;
  this->armed_ = false;
  if (this->client_ == nullptr)
    return;
  const uint32_t elapsed = millis() - this->armed_ms_;
  if (xr806_wlan_unusable()) {
    // The core hung during standby ("Device cannot wakeup"); the driver's recovery owns it now.
    ESP_LOGW(TAG, "Woke after %" PRIu32 " ms (wlan=%d timer=%d gpio=%d): the WLAN driver failed during standby",
             elapsed, event != nullptr && event->wake_wlan, event != nullptr && event->wake_timer,
             event != nullptr && event->wake_gpio);
    this->close_("the WLAN driver failed");
    this->client_ = nullptr;
    return;
  }
  if (this->host_sleep_)
    xr806_keepalive_host_awake();

  // A frame in flight is counted once its ACK arrives; the firmware only handles ACKs while the keepalive is on.
  // One still unacknowledged after the wait is the first frame the host sends below, with the same sequence number
  // and bytes: a plain TCP retransmission, which Home Assistant drops if its ACK was what got lost.
  xr806_keepalive_state_t state{};
  bool ok = xr806_keepalive_read_state(&state);
  const uint32_t wait_start = millis();
  while (ok && state.in_flight && millis() - wait_start < ACK_WAIT_MS) {
    delay(10);  // NOLINT: bounded, right after the wake
    ok = xr806_keepalive_read_state(&state);
  }
  // Timers that stopped firing: read them before the keepalive is stopped, which takes them out of the list.
  if (ok && this->frame_len_ != 0) {
    const uint32_t sent_so_far = (state.seq - this->snd_nxt_) / this->frame_len_;
    const uint32_t expected = std::min<uint32_t>(elapsed / (this->period_s_ * 1000U), this->frame_count_);
    if (state.in_flight || sent_so_far + 2 < expected)
      xr806_keepalive_log_timers();
  }
  // A firmware that did not stop may still send on the connection, so lwIP must not take it over
  const bool stopped = xr806_keepalive_stop();
  ok = ok && xr806_keepalive_read_state(&state);

  ESP_LOGD(TAG,
           "Firmware state: seq %08" PRIX32 " (lwIP %08" PRIX32 ") ack %08" PRIX32 " (lwIP %08" PRIX32
           ") IP ID %" PRIu32 " retries %u in flight %d, read %s",
           state.seq, this->snd_nxt_, state.ack, this->rcv_nxt_, state.ip_id, state.retries, state.in_flight,
           ok ? LOG_STR_LITERAL("ok") : LOG_STR_LITERAL("failed"));
  bool alive = false;
  for (const auto &conn : api::global_api_server->active_clients())
    alive = alive || conn.get() == this->client_;
  // The firmware adds the frame length to its sequence for every frame Home Assistant acknowledged; the IP ID
  // also counts other frames, such as acknowledgements, so it is only logged.
  const uint32_t advanced = state.seq - this->snd_nxt_;
  const uint32_t sent = this->frame_len_ != 0 ? advanced / this->frame_len_ : 0;
  ESP_LOGI(TAG,
           "Woke after %" PRIu32 " ms (wlan=%d timer=%d gpio=%d): firmware sent %" PRIu32
           " of %u frames, seq %08" PRIX32 "%s",
           elapsed, event != nullptr && event->wake_wlan, event != nullptr && event->wake_timer,
           event != nullptr && event->wake_gpio, sent, this->frame_count_, state.seq,
           state.in_flight ? LOG_STR_LITERAL(", one still unacknowledged") : LOG_STR_LITERAL(""));
  if (!alive) {
    ESP_LOGI(TAG, "The API connection is gone");
  } else if (!ok) {
    this->close_("could not read the firmware state");
  } else if (!stopped) {
    this->close_("could not stop the firmware keepalive");
  } else if (sent > this->frame_count_ || (state.in_flight && sent == this->frame_count_) ||
             advanced != sent * this->frame_len_) {
    this->close_("the firmware state does not match the frames");
  } else if (xr806_offload_advance(this->fd_, sent * this->frame_len_) != 0) {
    this->close_("lwIP could not take over the sequence numbers");
  } else if (this->send_unsent_(sent)) {
    // After a planned wake the host sends only the spare frame; the driver's stay-awake wait covers that.
    if (this->frame_count_ - sent > 1)
      this->burst_ms_ = millis();
    // Only after a sleep: a cancelled or refused one sent nothing on the firmware's behalf, and the loop must not
    // wait here
    if (event != nullptr && !event->refused)
      this->await_peer_message_();
    ESP_LOGD(TAG, "Resynced: lwIP sequence +%" PRIu32 " bytes, %" PRIu32 " held frames sent by the host%s",
             sent * this->frame_len_, this->frame_count_ - sent,
             state.in_flight ? LOG_STR_LITERAL(", the unacknowledged one again") : LOG_STR_LITERAL(""));
  }
  this->client_ = nullptr;
}

}  // namespace esphome::libretiny_power_management

#endif

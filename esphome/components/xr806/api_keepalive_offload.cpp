#include "api_keepalive_offload.h"

#if defined(USE_XR806) && defined(USE_API) && defined(USE_XR806_STANDBY_CONTROLLER) && \
    defined(USE_XR806_API_KEEPALIVE_OFFLOAD)

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cstring>

#include "esphome/components/api/api_server.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "api_offload_lwip.h"
#include "wlan_fw_swap.h"
#include "wlan_mib.h"

extern "C" {
// The WLAN declarations depend on CONFIG_WLAN from the project configuration.
#include "xr_config.h"
#include "net/wlan/wlan.h"
#include "net/wlan/wlan_ext_req.h"
#include "lwip/sockets.h"
#include "lwip/netif.h"
#include "kernel/os/os_thread.h"
#include "driver/chip/hal_wakeup.h"
}

namespace {

// The keepalive module of the WLAN firmware (build_support/wlan_keepalive/keepalive.c) sends the frames from one
// block in its data, back to back. The host writes them through the WLAN RAM window and reads the module's state
// there; the addresses are fixed by build_support/wlan_fw_module.py.
constexpr uint32_t KEEPALIVE_ADDRESS = 0x0900BB8C;
constexpr uint32_t FRAMES_ADDRESS = KEEPALIVE_ADDRESS + 0x3C;
constexpr uintptr_t FRAMES_APP_ADDRESS = 0x6800C000 + (FRAMES_ADDRESS - 0x09000000);
constexpr size_t FRAME_BYTES = 704;

// The build links with --wrap=lwip_write --wrap=lwip_writev when the keepalive is enabled. While a capture is open
// on the main loop, what the API writes is kept here instead of going out, so the API's own Noise code encrypts the
// frames and the API component needs no change.
struct FrameCapture {
  OS_ThreadHandle_t task{nullptr};
  int fd{-1};
  uint16_t len{0};
  bool overflow{false};
  uint8_t data[FRAME_BYTES];
};
FrameCapture frame_capture;
// millis() of the last write that went out through lwIP, on any socket.
volatile uint32_t last_write_ms = 0;

bool capturing_here() { return frame_capture.task != nullptr && frame_capture.task == OS_ThreadGetCurrentHandle(); }

// Keeps the bytes of the first socket written to during the capture; reports them all as sent.
ssize_t capture_write(int fd, const void *data, size_t size) {
  if (frame_capture.fd < 0)
    frame_capture.fd = fd;
  if (fd != frame_capture.fd || frame_capture.len + size > sizeof(frame_capture.data)) {
    frame_capture.overflow = true;
  } else {
    memcpy(frame_capture.data + frame_capture.len, data, size);
    frame_capture.len += size;
  }
  return static_cast<ssize_t>(size);
}

}  // namespace

extern "C" {
ssize_t __real_lwip_write(int s, const void *data, size_t size);
ssize_t __real_lwip_writev(int s, const struct iovec *iov, int iovcnt);

ssize_t __wrap_lwip_write(int s, const void *data, size_t size) {
  if (!capturing_here()) {
    last_write_ms = esphome::millis();
    return __real_lwip_write(s, data, size);
  }
  return capture_write(s, data, size);
}

ssize_t __wrap_lwip_writev(int s, const struct iovec *iov, int iovcnt) {
  if (!capturing_here()) {
    last_write_ms = esphome::millis();
    return __real_lwip_writev(s, iov, iovcnt);
  }
  ssize_t total = 0;
  for (int i = 0; i < iovcnt; ++i)
    total += capture_write(s, iov[i].iov_base, iov[i].iov_len);
  return total;
}
}

namespace esphome::xr806 {

ESPHOME_LOG_TAG(TAG, "xr806.api_offload");

static constexpr uint8_t SERVER = 0;
static constexpr uint16_t IP_ID_INIT = 1;
static constexpr uint8_t TX_TIMEOUT_S = 5;
static constexpr uint8_t TX_RETRIES = 3;
static constexpr uint16_t PROTOCOL_TCP = 0x01;
// Run-time state of the keepalive module (WLAN core addresses): sequence, acknowledgement, IP ID, and a word with
// the retry count (byte 0) and the frame-in-flight flag (byte 1).
static constexpr uint32_t STATE_ADDRESS = KEEPALIVE_ADDRESS + 4;
static constexpr uint32_t STATE_WORDS = 4;
static constexpr uint32_t ACK_WAIT_MS = 500;
// Home Assistant pings when it received nothing for 20 s. The first firmware frame goes out one period after
// arming, so the time since the last write plus one period must stay below this.
static constexpr uint32_t PEER_PING_LIMIT_MS = 17000;
// Home Assistant checks at this interval whether it received anything and pings if not (aioesphomeapi keepalive),
// so its ping comes one to two intervals after the last frame.
static constexpr uint32_t PEER_IDLE_PING_MS = 20000;
static constexpr uint32_t PERIOD_SLACK_MS = 1000;
// The WLAN driver refused to suspend right after the host sent many held frames; wait this long after such a burst.
static constexpr uint32_t SETTLE_MS = 2000;
// How long one standby attempt waits for the driver's stay-awake timer (wlan_driver_stay_awake()), which runs for
// about 350 ms here.
static constexpr uint16_t STAY_AWAKE_WAIT_MS = 500;
// A wait belongs to an earlier standby attempt when nothing asked for this long.
static constexpr uint32_t STAY_AWAKE_ATTEMPT_GAP_MS = 2000;
// lwIP holds the small ping back (Nagle) until the frames sent before it are acknowledged.
static constexpr uint32_t PEER_ANSWER_WAIT_MS = 1000;
// How long the held frames may wait for room in lwIP's send buffer.
static constexpr uint32_t HELD_FRAMES_WAIT_MS = 1000;

// Diagnostics for keepalive timers that stopped firing while the WLAN core still answers: the ROM's timer list
// (head at 0xFFF01C6C: first node, ..., +0x14 processing flag), the period and retransmit timers of server 0
// ({next, prev, expiry, callback, argument}) and the WLAN core's microsecond clock.
static constexpr uint32_t TIMER_LIST_HEAD = 0xFFF01C6C;
static constexpr uint32_t PERIOD_TIMER = KEEPALIVE_ADDRESS + 0x14;
static constexpr uint32_t RETRANSMIT_TIMER = KEEPALIVE_ADDRESS + 0x28;
// Timer time as the ROM computes it: hardware counter plus an offset kept in RAM.
static constexpr uint32_t WLAN_CLOCK = 0x0AC00004;
static constexpr uint32_t WLAN_CLOCK_OFFSET = 0xFFF0560C;
static constexpr uint32_t TIMER_WALK_MAX = 12;

static void print_timer_diagnostics() {
  uint32_t head[6]{};
  uint32_t clock = 0;
  uint32_t clock_offset = 0;
  uint32_t period[5]{};
  uint32_t retransmit[5]{};
  wlan_read_words(TIMER_LIST_HEAD, head, 6);
  wlan_read_words(WLAN_CLOCK, &clock, 1);
  wlan_read_words(WLAN_CLOCK_OFFSET, &clock_offset, 1);
  wlan_read_words(PERIOD_TIMER, period, 5);
  wlan_read_words(RETRANSMIT_TIMER, retransmit, 5);
  ESP_LOGW(TAG,
           "WLAN timers: now %08" PRIX32 " (counter %08" PRIX32 " + %08" PRIX32 "), list head %08" PRIX32
           " busy %" PRIu32 " flags %08" PRIX32,
           clock + clock_offset, clock, clock_offset, head[0], head[5], head[1]);
  ESP_LOGW(TAG, "  period     %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32, period[0], period[1],
           period[2], period[3], period[4]);
  ESP_LOGW(TAG, "  retransmit %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32 " %08" PRIX32, retransmit[0],
           retransmit[1], retransmit[2], retransmit[3], retransmit[4]);
  uint32_t node = head[0];
  for (uint32_t i = 0; i < TIMER_WALK_MAX && node != 0; ++i) {
    uint32_t t[5]{};
    if (wlan_read_words(node, t, 5) != 0)
      break;
    ESP_LOGW(TAG,
             "  node %08" PRIX32 ": next %08" PRIX32 " prev %08" PRIX32 " expiry %08" PRIX32 " cb %08" PRIX32
             " arg %08" PRIX32,
             node, t[0], t[1], t[2], t[3], t[4]);
    node = t[0];
  }
}

// The firmware commands take large structures; keep them off the main loop stack.
static union {
  wlan_ext_p2p_svr_set_t svr;
  wlan_ext_p2p_kpalive_param_set_t kpalive;
} offload_cmd;

// After a hang ("Device cannot wakeup") the driver sets bh_error, takes the link down and starts a task that deletes
// and recreates its interface state; requests in that window fault the CPU. bh_error is cleared again early in that
// recovery, so the link state is checked too: it stays down until the station has joined again.
static bool wlan_unusable() {
  struct netif *nif = wlan_netif_get(WLAN_MODE_STA);
  return wlan_driver_failed() || nif == nullptr || !netif_is_link_up(nif);
}

static int request(wlan_ext_cmd_t cmd, uint32_t param) {
  if (wlan_unusable())
    return -1;
  return wlan_ext_request(wlan_netif_get(WLAN_MODE_STA), cmd, param);
}

struct FirmwareState {
  uint32_t seq;
  uint32_t ack;
  uint32_t ip_id;
  uint8_t retries;
  bool in_flight;
};

static bool read_state(FirmwareState &state) {
  uint32_t words[STATE_WORDS];
  if (wlan_read_words(STATE_ADDRESS, words, STATE_WORDS) != 0)
    return false;
  state.seq = words[0];
  state.ack = words[1];
  state.ip_id = words[2];
  state.retries = words[3] & 0xFF;
  state.in_flight = ((words[3] >> 8) & 0xFF) != 0;
  return true;
}

bool XR806APIKeepaliveOffload::capture_frames_(api::APIConnection *client, uint32_t max_frames) {
  frame_capture.fd = -1;
  frame_capture.len = 0;
  frame_capture.overflow = false;
  frame_capture.task = OS_ThreadGetCurrentHandle();
  uint8_t count = 0;
  uint16_t len = 0;
  while (true) {
    const uint16_t before = frame_capture.len;
    if (!client->send_message(api::PingResponse{}) || frame_capture.overflow)
      break;
    const uint16_t written = frame_capture.len - before;
    if (written == 0 || (len != 0 && written != len))
      break;
    len = written;
    ++count;
    if (count == FRAME_BYTES / len || count >= max_frames)
      break;
  }
  frame_capture.task = nullptr;
  this->fd_ = frame_capture.fd;
  this->frame_len_ = len;
  this->frame_count_ = count;
  // A Noise frame starts with indicator 1; a plaintext connection cannot be offloaded. A write of another length
  // than the frames stays in the capture with its nonce used, so the capture holds nothing else.
  return count != 0 && frame_capture.data[0] == 0x01 && !frame_capture.overflow && frame_capture.len == count * len;
}

bool XR806APIKeepaliveOffload::configure_firmware_() {
  xr806_offload_tcp tcp{};
  const int read = xr806_offload_read_tcp(this->fd_, wlan_netif_get(WLAN_MODE_STA), &tcp);
  if (read != 0 || !tcp.established) {
    ESP_LOGW(TAG, "Not armed: TCP state %d, established %u", read, static_cast<unsigned>(tcp.established));
    return false;
  }
  this->snd_nxt_ = tcp.snd_nxt;
  this->rcv_nxt_ = tcp.rcv_nxt;

  auto &svr = offload_cmd.svr;
  memset(&svr, 0, sizeof(svr));
  memcpy(svr.SrcIPv4Addr, tcp.local_ip, sizeof(svr.SrcIPv4Addr));
  auto &server = svr.P2PServerCfgs[SERVER];
  server.Enable = 1;
  server.IPIdInit = IP_ID_INIT;
  server.TcpSeqInit = tcp.snd_nxt;
  server.TcpAckInit = tcp.rcv_nxt;
  memcpy(server.DstIPv4Addr, tcp.remote_ip, sizeof(server.DstIPv4Addr));
  server.SrcPort = tcp.local_port;
  server.DstPort = tcp.remote_port;
  memcpy(server.DstMacAddr, tcp.next_hop_mac, sizeof(server.DstMacAddr));
  server.TcpOrUdp = PROTOCOL_TCP;
  if (request(WLAN_EXT_CMD_SET_P2P_SVR, reinterpret_cast<uint32_t>(&svr)) != 0)
    return false;

  // The frames go into the module's data before the keepalive is switched on. The window takes 32-bit accesses.
  const size_t frame_words = (static_cast<size_t>(this->frame_count_) * this->frame_len_ + 3) / 4;
  auto *frames = reinterpret_cast<volatile uint32_t *>(FRAMES_APP_ADDRESS);
  uint32_t last = 0;
  for (size_t w = 0; w < frame_words; ++w) {
    memcpy(&last, frame_capture.data + w * 4, std::min<size_t>(4, sizeof(frame_capture.data) - w * 4));
    frames[w] = last;
  }
  // Read the last word back through the firmware, which also confirms the window mapping.
  uint32_t check = 0;
  if (wlan_read_words(FRAMES_ADDRESS + (frame_words - 1) * 4, &check, 1) != 0 || check != last) {
    ESP_LOGW(TAG, "Not armed: the frames read back %08" PRIX32, check);
    return false;
  }

  auto &kpalive = offload_cmd.kpalive;
  memset(&kpalive, 0, sizeof(kpalive));
  kpalive.KeepAlivePeriod_s = this->period_s_;
  kpalive.TxTimeOut_s = TX_TIMEOUT_S;
  kpalive.TxRetryLimit = TX_RETRIES;
  // The module counts this byte down for every frame it builds and sends nothing more after it reached zero, so
  // that Home Assistant's own ping wakes the host.
  kpalive.reserved1 = this->wake_frames_;
  auto &slot = kpalive.P2PKeepAliveParamCfgs[SERVER];
  slot.Enable = 1;
  slot.PayloadLen = this->frame_len_;
  slot.Payload[0] = this->frame_count_;
  if (request(WLAN_EXT_CMD_SET_P2P_KPALIVE_CFG, reinterpret_cast<uint32_t>(&kpalive)) != 0)
    return false;
  if (this->host_sleep_ && request(WLAN_EXT_CMD_SET_P2P_HOST_SLEEP, 1) != 0)
    return false;
  ESP_LOGI(TAG, "Armed: %u frames of %u bytes every %u s, %u.%u.%u.%u:%u -> %u.%u.%u.%u:%u, seq %08" PRIX32,
           this->frame_count_, this->frame_len_, this->period_s_, tcp.local_ip[0], tcp.local_ip[1], tcp.local_ip[2],
           tcp.local_ip[3], tcp.local_port, tcp.remote_ip[0], tcp.remote_ip[1], tcp.remote_ip[2], tcp.remote_ip[3],
           tcp.remote_port, tcp.snd_nxt);
  return true;
}

void XR806APIKeepaliveOffload::stop_firmware_() {
  memset(&offload_cmd.kpalive, 0, sizeof(offload_cmd.kpalive));
  request(WLAN_EXT_CMD_SET_P2P_KPALIVE_CFG, reinterpret_cast<uint32_t>(&offload_cmd.kpalive));
}

// The held frames lie back to back in the capture, so they go out in one write. Written one by one, each became a
// segment of its own, and after a wake soon after arming (none sent by the firmware, 24 held) lwIP's queue of
// unacknowledged segments (17 on LibreTiny) filled up before Home Assistant acknowledged the first ones.
bool XR806APIKeepaliveOffload::send_unsent_(uint32_t from) {
  if (from >= this->frame_count_)
    return true;
  const uint8_t *data = frame_capture.data + from * this->frame_len_;
  size_t left = (this->frame_count_ - from) * this->frame_len_;
  const uint32_t start = millis();
  while (left != 0) {
    const ssize_t written = __real_lwip_write(this->fd_, data, left);
    if (written > 0) {
      data += written;
      left -= static_cast<size_t>(written);
      last_write_ms = millis();
      continue;
    }
    // A full send buffer empties as Home Assistant acknowledges; the rest of a frame must still follow.
    const int error = errno;
    if (written < 0 && (error == EAGAIN || error == EWOULDBLOCK) && millis() - start < HELD_FRAMES_WAIT_MS) {
      delay(10);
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
void XR806APIKeepaliveOffload::await_peer_message_() {
  if (!this->client_->send_message(api::PingRequest{}))
    return;
  const uint32_t start = millis();
  while (millis() - start < PEER_ANSWER_WAIT_MS) {
    int pending = 0;
    if (lwip_ioctl(this->fd_, FIONREAD, &pending) != 0 || pending > 0)
      return;
    delay(5);
  }
  ESP_LOGD(TAG, "No answer to the ping within %" PRIu32 " ms", PEER_ANSWER_WAIT_MS);
}

void XR806APIKeepaliveOffload::close_(const char *reason) {
  ESP_LOGW(TAG, "Closing the API connection: %s", reason);
  for (const auto &conn : api::global_api_server->active_clients()) {
    if (conn.get() == this->client_)
      this->client_->on_fatal_error();
  }
}

static XR806APIKeepaliveOffload *armed_instance = nullptr;

bool XR806APIKeepaliveOffload::planned_wake() {
  // The module counted the stop count (top byte of this word) down to zero: it sent
  // its last frame, and what woke the host is Home Assistant's ping after that silence.
  static constexpr uint32_t WAKE_COUNTDOWN_WORD = KEEPALIVE_ADDRESS;
  uint32_t word = 0;
  if (this->client_ == nullptr || wlan_unusable() || wlan_read_words(WAKE_COUNTDOWN_WORD, &word, 1) != 0)
    return false;
  return (word >> 24) == 0;
}

// What keepalive_offload_wait_for_driver() waited in the current standby attempt.
static uint16_t last_moment_wait_ms = 0;

void keepalive_offload_wait_for_driver() {
  // The timer runs for about 350 ms; a network with broadcasts at every DTIM beacon keeps it running.
  static constexpr uint16_t MAX_WAIT_MS = 400;
  static constexpr uint16_t STEP_MS = 10;
  last_moment_wait_ms = 0;
  if (wlan_unusable())
    return;
  // Logged by disarm() after the wake: a line written here would be cut off by the suspend.
  while (last_moment_wait_ms < MAX_WAIT_MS && wlan_driver_stay_awake()) {
    delay(STEP_MS);
    last_moment_wait_ms += STEP_MS;
  }
}

bool keepalive_offload_planned_wake() { return armed_instance != nullptr && armed_instance->planned_wake(); }

static api::APIConnection *single_client() {
  api::APIConnection *client = nullptr;
  size_t count = 0;
  for (const auto &conn : api::global_api_server->active_clients()) {
    client = conn.get();
    ++count;
  }
  return count == 1 && client->is_authenticated() ? client : nullptr;
}

bool XR806APIKeepaliveOffload::ready_for_standby() {
  auto *controller = standby_controller();
  if (!this->enabled() || controller == nullptr || !controller->stay_connected() || !wlan_fw_patched_active())
    return true;
  const uint32_t now = millis();
  if (now - this->burst_ms_ < SETTLE_MS)
    return false;
  auto *client = single_client();
  if (client == nullptr)
    return true;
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

bool XR806APIKeepaliveOffload::driver_may_suspend_(uint32_t now) {
  const uint32_t since_asked = now - this->stay_awake_asked_ms_;
  this->stay_awake_asked_ms_ = now;
  if (since_asked >= STAY_AWAKE_ATTEMPT_GAP_MS)
    this->stay_awake_waited_ms_ = 0;
  // One standby attempt waits STAY_AWAKE_WAIT_MS in all, whatever the coordinator's quiet time is: a network with
  // broadcasts at every DTIM keeps the timer running. disarm() starts the next attempt.
  if (this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS || wlan_unusable() || !wlan_driver_stay_awake())
    return true;
  const uint32_t waited = this->stay_awake_waited_ms_ + (since_asked < STAY_AWAKE_ATTEMPT_GAP_MS ? since_asked : 0);
  this->stay_awake_waited_ms_ = static_cast<uint16_t>(std::min<uint32_t>(waited, STAY_AWAKE_WAIT_MS));
  return this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS;
}

void XR806APIKeepaliveOffload::arm(uint32_t timer_left_ms) {
  this->client_ = nullptr;
  auto *controller = standby_controller();
  if (!this->enabled() || controller == nullptr || !controller->stay_connected() || wlan_unusable())
    return;
  if (!wlan_fw_patched_active()) {
    ESP_LOGD(TAG, "Not armed: the patched WLAN firmware is not running yet");
    return;
  }
  api::APIConnection *client = single_client();
  if (client == nullptr)
    return;

  // Neither the host's own timer nor a wake reported by the firmware may end the sleep: both occasionally left the
  // WLAN core unable to answer (driver: "Device cannot wakeup"). Data from Home Assistant never did. So the firmware
  // sends W frames and stops; Home Assistant pings one to two PEER_IDLE_PING_MS after the last one, and that ping
  // wakes the host. Every frame takes a Noise nonce and the host sends those the firmware did not; one spare frame
  // answers the ping right after the wake.
  const uint32_t period_ms = this->period_s_ * 1000U;
  const uint32_t awake_ms = timer_left_ms > 2 * PEER_IDLE_PING_MS ? timer_left_ms - (2 * PEER_IDLE_PING_MS) : 0;
  // The deadline was set a moment before this runs; without the slack a full period would lose its last frame.
  const uint32_t wake_frames = std::max<uint32_t>(1, (awake_ms + PERIOD_SLACK_MS) / period_ms);
  if (!this->capture_frames_(client, wake_frames + 1)) {
    if (this->frame_count_ == 0 && frame_capture.len == 0)
      return;  // Nothing reached the socket, so no nonce was used.
    this->client_ = client;
    this->close_("could not capture the keepalive frames");
    this->client_ = nullptr;
    return;
  }
  this->client_ = client;
  this->armed_ms_ = millis();
  if (this->stay_awake_waited_ms_ != 0) {
    ESP_LOGD(
        TAG, "Standby waited %u ms for the WLAN driver's stay-awake timer%s", this->stay_awake_waited_ms_,
        this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS ? LOG_STR_LITERAL(" and went ahead") : LOG_STR_LITERAL(""));
  }
  this->wake_frames_ =
      static_cast<uint8_t>(std::min<uint32_t>(wake_frames, this->frame_count_ > 1 ? this->frame_count_ - 1 : 1));
  if (!this->configure_firmware_()) {
    // The frames hold Noise nonces: send them now so both sides stay in step.
    ESP_LOGW(TAG, "Firmware refused the keepalive configuration");
    this->stop_firmware_();
    memset(&offload_cmd.svr, 0, sizeof(offload_cmd.svr));
    request(WLAN_EXT_CMD_SET_P2P_SVR, reinterpret_cast<uint32_t>(&offload_cmd.svr));
    // A failed send closes the connection itself; nothing is armed either way.
    (void) this->send_unsent_(0);
    this->burst_ms_ = millis();
    this->client_ = nullptr;
    return;
  }
  // Backup timer, for a peer that does not ping: after its ping is due (one to two PEER_IDLE_PING_MS after the last
  // frame) and before it gives up.
  const uint32_t list_ms = (static_cast<uint32_t>(this->wake_frames_) * period_ms) + (3 * PEER_IDLE_PING_MS);
  HAL_Wakeup_SetTimer_mS(list_ms);
  armed_instance = this;
  ESP_LOGD(TAG,
           "Armed details: seq %08" PRIX32 " ack %08" PRIX32 " IP ID %u, firmware stops after frame %u, "
           "backup timer %" PRIu32 " ms",
           this->snd_nxt_, this->rcv_nxt_, IP_ID_INIT, this->wake_frames_, list_ms);
}

void XR806APIKeepaliveOffload::disarm(const XR806StandbyResume *event) {
  if (last_moment_wait_ms != 0) {
    ESP_LOGD(TAG, "The suspend waited %u ms for the WLAN driver's stay-awake timer", last_moment_wait_ms);
    last_moment_wait_ms = 0;
  }
  this->stay_awake_waited_ms_ = 0;
  armed_instance = nullptr;
  if (this->client_ == nullptr)
    return;
  const uint32_t elapsed = millis() - this->armed_ms_;
  if (wlan_unusable()) {
    // The core hung during standby ("Device cannot wakeup"); the driver's recovery owns it now.
    ESP_LOGW(TAG, "Woke after %" PRIu32 " ms (wlan=%d timer=%d gpio=%d): the WLAN driver failed during standby",
             elapsed, event != nullptr && event->wake_wlan, event != nullptr && event->wake_timer,
             event != nullptr && event->wake_gpio);
    this->close_("the WLAN driver failed");
    this->client_ = nullptr;
    return;
  }
  if (this->host_sleep_)
    request(WLAN_EXT_CMD_SET_P2P_HOST_SLEEP, 0);

  // A frame in flight is counted once its ACK arrives; the firmware only handles ACKs while the keepalive is on.
  FirmwareState state{};
  bool ok = read_state(state);
  const uint32_t wait_start = millis();
  while (ok && state.in_flight && millis() - wait_start < ACK_WAIT_MS) {
    delay(10);
    ok = read_state(state);
  }
  // Timers that stopped firing: read them before stop_firmware_() takes them out of the list.
  if (ok && this->frame_len_ != 0) {
    const uint32_t sent_so_far = (state.seq - this->snd_nxt_) / this->frame_len_;
    const uint32_t expected = std::min<uint32_t>(elapsed / (this->period_s_ * 1000U), this->frame_count_);
    if (state.in_flight || sent_so_far + 2 < expected)
      print_timer_diagnostics();
  }
  this->stop_firmware_();
  ok = ok && read_state(state);
  memset(&offload_cmd.svr, 0, sizeof(offload_cmd.svr));
  request(WLAN_EXT_CMD_SET_P2P_SVR, reinterpret_cast<uint32_t>(&offload_cmd.svr));
  wlan_ext_p2p_state_set(WLAN_EXT_P2P_STATE_INIT);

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
           state.in_flight ? ", one still unacknowledged" : "");
  if (!alive) {
    ESP_LOGI(TAG, "The API connection is gone");
  } else if (!ok) {
    this->close_("could not read the firmware state");
  } else if (state.in_flight) {
    this->close_("a frame is still unacknowledged");
  } else if (sent > this->frame_count_ || advanced != sent * this->frame_len_) {
    this->close_("the firmware state does not match the frames");
  } else if (xr806_offload_advance(this->fd_, sent * this->frame_len_) != 0) {
    this->close_("lwIP could not take over the sequence numbers");
  } else if (this->send_unsent_(sent)) {
    // After a planned wake the host sends only the spare frame; the driver's stay-awake wait covers that.
    if (this->frame_count_ - sent > 1)
      this->burst_ms_ = millis();
    this->await_peer_message_();
    ESP_LOGD(TAG, "Resynced: lwIP sequence +%" PRIu32 " bytes, %" PRIu32 " held frames sent by the host",
             sent * this->frame_len_, this->frame_count_ - sent);
  }
  this->client_ = nullptr;
}

}  // namespace esphome::xr806

#endif

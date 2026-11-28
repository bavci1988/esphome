// See xr806_standby_sim.h. The device's standby controller is compiled into this file: without
// USE_XR806_STANDBY_CONTROLLER its source is empty, and the host build does not define it.
#ifndef USE_TUYA_LOW_POWER
#define USE_TUYA_LOW_POWER
#endif
#define USE_XR806_STANDBY_CONTROLLER
#define USE_XR806_LOWPOWER
#define USE_XR806_API_KEEPALIVE_OFFLOAD

namespace esphome::xr806 {
// Declared by api_keepalive_offload.h and wlan_fw_swap.h on the device; those need the network stack. The
// simulation implements them below. The postpone hook is the one of the controller before commit 3a7b6e120; the
// current controller does not call it.
void keepalive_offload_wait_for_driver();
bool keepalive_offload_postpone_for_driver();
bool keepalive_offload_planned_wake();
bool wlan_fw_recover_after_hang();
}  // namespace esphome::xr806

#include "esphome/components/xr806/standby_controller.cpp"  // NOLINT(bugprone-suspicious-include)

#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <deque>
#include <memory>
#include <random>

#include "esphome/components/logger/logger.h"
#include "esphome/core/application.h"
#include "tuya_low_power_test_support.h"
#include "xr806_standby_sim.h"

namespace esphome::tuya::testing {
namespace {

// ---- Simulated time -------------------------------------------------------------------------------------------
// The code under test reads the time with millis() and waits with delay(), which on the host are clock_gettime()
// and nanosleep(). Both are replaced below. While a simulation runs, the monotonic clock is the simulated time and
// a sleep only moves it; otherwise the real calls are used. The clock never runs backwards: what a simulation
// added stays added, so other tests in the same program see a clock that jumped forward once.
bool sim_active = false;      // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
int64_t sim_ns = 0;           // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
int64_t clock_offset_ns = 0;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

int64_t real_monotonic_ns() {
  struct timespec ts {};
  syscall(SYS_clock_gettime, CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

class World;
World *world = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

constexpr uint64_t NEVER = UINT64_MAX;
constexpr size_t TRACE_LINES = 60;  // kept for the report of a violation
constexpr uint32_t TICK_MS = 16;    // one pass of the device's main loop
constexpr uint32_t WAKE_PIN = 20;   // PA20, the MCU's wake line wk=20
constexpr uint32_t WAKE_EVENT_GPIO = 1U << (WAKE_PIN - 10);
constexpr uint32_t WAKE_EVENT_TIMER = xr806::XR806StandbyCoordinatorState::WAKE_TIMER;
constexpr uint32_t WAKE_EVENT_WLAN = xr806::XR806StandbyCoordinatorState::WAKE_WLAN;
constexpr int SUSPEND_REFUSED = 131072;  // what pm_enter_mode_timeout() returns when the WLAN driver refuses
constexpr uint32_t DRIVER_STAY_AWAKE_MS = 350;
constexpr uint32_t HA_PING_GRID_MS = 20000;
const std::string PRODUCT = R"({"p":"ihedujbuli6hsx9b","v":"1.3.1p","wk":20,"mwk":28,"sm":1})";

// The first bytes of a frame's payload, for the trace
std::string hex_payload(const Frame &frame) {
  std::string text;
  char byte[4];
  for (size_t i = 0; i < frame.payload.size() && i < 5; ++i) {
    snprintf(byte, sizeof(byte), "%02X ", frame.payload[i]);
    text += byte;
  }
  return text;
}

struct Outgoing {
  uint64_t at;
  Frame frame;
  bool then_sleep;
};

class SimUart;
class Bridge;
class ApiOwner;
class ServicesOwner;

// ---- The world around the code under test -----------------------------------------------------------------------
class World {
 public:
  explicit World(const StandbySimConfig &config);
  ~World();
  StandbySimResult run();

  uint64_t now() const { return static_cast<uint64_t>(sim_ns / 1000000); }
  void advance(uint64_t ms, bool main_loop = false) {
    sim_ns += static_cast<int64_t>(ms) * 1000000;
    this->catch_up(main_loop);
  }
  /// Everything that is due by now: MCU frames, broadcasts, Home Assistant's ping, the browser. A command from
  /// Home Assistant is handed to the Tuya hub only between two passes of the main loop, as the API does.
  void catch_up(bool main_loop = false);
  void note(const char *format, ...) __attribute__((format(printf, 2, 3)));
  void violation(const char *format, ...) __attribute__((format(printf, 2, 3)));
  uint64_t after(uint32_t mean_ms);
  bool chance(uint32_t permille) { return permille != 0 && this->rng_() % 1000 < permille; }

  // The MCU
  void module_bytes(const uint8_t *data, size_t len);
  void mcu_handle(const Frame &frame);
  void mcu_send(uint64_t at, Frame frame, bool then_sleep = false);
  void mcu_plan_sleep(uint64_t at);
  void mcu_own_event(uint64_t at);
  bool mcu_wake_line_active() const { return this->now() < this->mcu_wake_line_until_; }

  // The WLAN driver and the SDK
  bool driver_stay_awake() {
    this->catch_up();
    return this->now() < this->stay_awake_until_;
  }
  void start_stay_awake(uint64_t at, uint32_t ms) {
    this->stay_awake_until_ = std::max(this->stay_awake_until_, at + ms);
  }
  int standby();
  void set_hw_timer(uint32_t ms) { this->hw_timer_ms_ = ms; }
  void clear_hw_timer() { this->hw_timer_ms_ = 0; }
  uint32_t wake_event() const { return this->wake_event_; }
  bool log_uart_busy() const { return this->now() < this->log_uart_busy_until_ms_; }
  GPIO_InitParam &gpio(uint32_t pin) { return this->gpio_[pin % 64]; }

  // Home Assistant
  void ha_received(uint64_t at);
  uint64_t ha_last_rx() const { return this->ha_last_rx_; }
  bool api_busy() const { return this->now() < this->api_busy_until_; }
  bool web_busy() const { return this->now() < this->web_busy_until_; }
  void excuse(uint64_t until) { this->excuse_until_ = std::max(this->excuse_until_, until); }

  const StandbySimConfig &config;
  StandbySimResult result;
  std::unique_ptr<xr806::XR806LowPowerPolicy> policy;
  xr806::XR806StandbyController controller;
  TuyaUART tuya;
  FakePin mcu_wake_pin;
  std::unique_ptr<SimUart> uart;
  std::unique_ptr<Bridge> bridge;
  std::unique_ptr<ApiOwner> api;
  std::unique_ptr<ServicesOwner> services;
  uint8_t postpones{0};  // of the postpone hook

 protected:
  void check_invariants_();

  std::mt19937 rng_;
  uint64_t start_ms_{0};
  uint64_t last_wake_ms_{0};
  uint64_t excuse_until_{0};
  bool awake_flagged_{false};

  // MCU
  bool mcu_asleep_{false};
  uint64_t mcu_asleep_since_{0};
  int mcu_pulses_seen_{0};
  uint64_t mcu_deaf_until_{0};
  uint64_t mcu_wake_line_until_{0};
  uint64_t mcu_next_event_{NEVER};
  uint64_t mcu_next_deaf_{NEVER};
  std::deque<Outgoing> mcu_outbox_;
  std::vector<uint8_t> module_tx_;
  uint64_t last_uart_activity_{0};
  uint64_t consent_ms_{0};
  bool notice_sent_{false};  // CMD12/01 since the last consent

  // Driver, SDK
  uint64_t stay_awake_until_{0};
  uint64_t next_broadcast_{NEVER};
  uint32_t hw_timer_ms_{0};
  uint32_t wake_event_{0};
  uint32_t wakes_{0};
  logger::Logger *previous_logger_{nullptr};
  uint64_t log_uart_busy_until_ms_{0};
  GPIO_InitParam gpio_[64]{};

  // Network
  uint64_t ha_last_rx_{0};
  uint64_t ha_next_grid_{0};
  uint64_t api_busy_until_{0};
  uint64_t web_busy_until_{0};
  uint64_t next_web_{NEVER};
  uint64_t next_ha_command_{NEVER};
  bool ha_switch_{false};

  friend class Bridge;
  friend class ApiOwner;
  friend class ServicesOwner;
};

class SimUart final : public MockUART {
 public:
  void write_array(const uint8_t *data, size_t len) override { world->module_bytes(data, len); }
};

// Model of XR806TuyaLowPowerHost (esphome/components/xr806/tuya_low_power_host.h), which needs the XR806 UART
// and GPIO classes: every method forwards as the device's does.
class Bridge final : public TuyaLowPowerHost, public xr806::XR806StandbyParticipant {
 public:
  void set_mcu_synchronized(bool synchronized) override { world->policy->set_mcu_synchronized(synchronized); }
  bool ota_busy() const override { return false; }
  bool standby_supported() const override { return true; }
  int standby_wake_pin() const override { return world->controller.has_wake_pin() ? world->controller.wake_pin() : -1; }
  bool standby_requires_external_sync() const override { return world->controller.requires_external_sync(); }
  bool standby_may_quiesce() const override { return world->controller.may_quiesce(); }
  bool standby_services_quiesced() const override { return world->controller.services_quiesced(); }
  void request_preflight(bool requested) override { world->controller.request_preflight(requested); }
  bool preflight_requested() const override { return world->controller.preflight_requested(); }
  void request_standby(bool requested) override { world->controller.request_standby(requested); }
  bool standby_requested() const override { return world->policy->standby_requested(); }
  bool network_quiescing() const override { return world->policy->network_quiescing(); }
  bool standby_keeps_network() const override { return world->controller.stay_connected(); }
  int configure_wake_lines(int wake_gpio, int /*mcu_wake_gpio*/, bool /*mcu_wake_active_high*/,
                           bool create_mcu_wake_output) override {
    this->output_created_ = create_mcu_wake_output;
    if (wake_gpio != static_cast<int>(WAKE_PIN))
      return -1;
    if (!world->controller.has_wake_pin()) {
      world->controller.set_wake_pin(WAKE_PIN);
      world->controller.set_wake_falling(true);
    }
    return WAKE_PIN;
  }
  uint32_t standby_blockers() const override { return world->policy->blockers(); }
  GPIOPin *mcu_wake_output() override { return this->output_created_ ? &world->mcu_wake_pin : nullptr; }

  bool owns_uart() const override { return true; }
  bool prepare_for_standby() override { return world->tuya.low_power_prepare_for_standby(); }
  void standby_cancelled() override {
    const bool notified = world->notice_sent_;
    const uint32_t lost = world->result.lost_awake_notices;
    world->tuya.low_power_standby_cancelled();
    // The first cancel after CMD12/01 is the handshake's own; a later one withdraws the consent
    if (notified && !world->policy->standby_requested()) {
      ++world->result.cancelled_after_notice;
      world->note("attempt cancelled after CMD12/01: consent withdrawn%s",
                  world->result.lost_awake_notices != lost ? ", CMD12/00 not heard by the sleeping MCU" : "");
    }
  }
  void standby_resumed(const xr806::XR806StandbyResume &event) override {
    world->tuya.low_power_standby_resumed(event.expected_source, event.wake_gpio, event.wake_timer);
  }

 protected:
  bool output_created_{false};
};

// Model of XR806APIStandby and XR806APIKeepaliveOffload (api_standby.cpp, api_keepalive_offload.cpp), which need
// the API server and lwIP. One Home Assistant client stays connected; the WLAN firmware sends its frames.
class ApiOwner final : public xr806::XR806StandbyParticipant {
 public:
  // As in api_keepalive_offload.cpp
  static constexpr uint32_t SETTLE_MS = 2000;
  static constexpr uint32_t PEER_PING_LIMIT_MS = 17000;
  static constexpr uint32_t PEER_IDLE_PING_MS = 20000;
  static constexpr uint16_t STAY_AWAKE_WAIT_MS = 500;
  static constexpr uint32_t STAY_AWAKE_ATTEMPT_GAP_MS = 2000;
  static constexpr uint32_t MAX_FRAMES = 30;

  uint32_t owned_services() const override { return xr806::XR806LowPowerPolicy::API_BUSY; }
  bool may_quiesce() const override { return true; }  // stay_connected
  void standby_preflight(bool requested) override {
    bool idle = requested && !world->api_busy();
    if (idle && world->policy->standby_requested() && !this->ready_for_standby_())
      idle = false;
    world->policy->set_api_idle(idle);
  }
  bool prepare_for_standby() override { return !world->api_busy(); }
  void standby_committing() override { this->arm_(world->controller.wake_after_ms()); }
  void standby_cancelled() override {
    this->disarm_(false);
    world->policy->set_api_idle(false);
  }
  void standby_resumed(const xr806::XR806StandbyResume &event) override {
    this->disarm_(true, event.pm_return != 0);
    world->policy->set_api_idle(false);
  }
  /// After a WLAN wake while armed: the firmware had sent its last frame, so this is the planned wake.
  bool planned_wake() const { return this->armed_ && this->frames_sent_(world->now()) >= this->wake_frames_; }
  /// The time of the firmware's last frame up to at, 0 when it sent none.
  uint64_t last_firmware_frame(uint64_t at) const {
    const uint32_t sent = this->armed_ ? this->frames_sent_(at) : 0;
    return sent == 0 ? 0 : this->armed_ms_ + uint64_t{sent} * this->period_ms_();
  }
  void host_wrote(uint64_t at) { this->last_write_ms_ = at; }

 protected:
  uint32_t period_ms_() const { return world->config.ping_interval_s * 1000U; }
  uint32_t frames_sent_(uint64_t at) const {
    return static_cast<uint32_t>(std::min<uint64_t>((at - this->armed_ms_) / this->period_ms_(), this->wake_frames_));
  }

  bool ready_for_standby_() {
    const uint64_t now = world->now();
    if (now - this->burst_ms_ < SETTLE_MS)
      return false;
    if (now - this->last_write_ms_ + this->period_ms_() <= PEER_PING_LIMIT_MS)
      return this->driver_may_suspend_(now);
    // Home Assistant would ping before the first firmware frame: a ping response restarts its timer
    world->note("standby waits: %u ms since the last write, ping response first",
                static_cast<unsigned>(now - this->last_write_ms_));
    world->ha_received(now);
    this->last_write_ms_ = now;
    this->burst_ms_ = now;
    return false;
  }

  bool driver_may_suspend_(uint64_t now) {
    const uint64_t since_asked = now - this->stay_awake_asked_ms_;
    this->stay_awake_asked_ms_ = now;
    if (since_asked >= STAY_AWAKE_ATTEMPT_GAP_MS)
      this->stay_awake_waited_ms_ = 0;
    if (this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS || !world->driver_stay_awake()) {
      return true;
    }
    const uint64_t waited = this->stay_awake_waited_ms_ + (since_asked < STAY_AWAKE_ATTEMPT_GAP_MS ? since_asked : 0);
    this->stay_awake_waited_ms_ = static_cast<uint16_t>(std::min<uint64_t>(waited, STAY_AWAKE_WAIT_MS));
    return this->stay_awake_waited_ms_ >= STAY_AWAKE_WAIT_MS;
  }

  void arm_(uint32_t wake_after_ms) {
    const uint32_t awake_ms = wake_after_ms > 2 * PEER_IDLE_PING_MS ? wake_after_ms - 2 * PEER_IDLE_PING_MS : 0;
    const uint32_t wanted = std::max<uint32_t>(1, awake_ms / this->period_ms_());
    this->wake_frames_ = std::min<uint32_t>(wanted, MAX_FRAMES - 1);
    this->armed_ = true;
    this->armed_ms_ = world->now();
    // Backup timer, for a peer that does not ping
    HAL_Wakeup_SetTimer_mS(this->wake_frames_ * this->period_ms_() + 3 * PEER_IDLE_PING_MS);
  }

  void disarm_(bool resumed, bool refused = false) {
    this->stay_awake_waited_ms_ = 0;
    if (!this->armed_)
      return;
    const uint64_t now = world->now();
    // Home Assistant received the firmware's frames while the module slept
    for (uint32_t k = 1; k <= this->frames_sent_(now); ++k)
      world->ha_received(this->armed_ms_ + uint64_t{k} * this->period_ms_());
    this->armed_ = false;
    if (!resumed)
      return;
    if (refused) {
      // The device waits for the peer's message that woke it: "No answer to the ping within 1000 ms"
      delay(1000);
    }
    // The host sends the frames the firmware did not, at least the one held back as the answer to the ping
    world->ha_received(world->now());
    this->last_write_ms_ = world->now();
    this->burst_ms_ = world->now();
  }

  uint64_t armed_ms_{0};
  uint64_t burst_ms_{0};
  uint64_t last_write_ms_{0};
  uint64_t stay_awake_asked_ms_{0};
  uint32_t wake_frames_{0};
  uint16_t stay_awake_waited_ms_{0};
  bool armed_{false};
};

// Model of the WLAN, OTA, mDNS, web server and MQTT standby owners: idle while a standby is prepared, except
// the web server while a browser is connected.
class ServicesOwner final : public xr806::XR806StandbyParticipant {
 public:
  uint32_t owned_services() const override {
    using P = xr806::XR806LowPowerPolicy;
    return P::NETWORK_BUSY | P::OTA_BUSY | P::MDNS_BUSY | P::HTTP_BUSY | P::MQTT_BUSY;
  }
  void standby_preflight(bool requested) override {
    auto &p = *world->policy;
    p.set_network_idle(requested);
    p.set_ota_idle(requested);
    p.set_mdns_idle(requested);
    p.set_mqtt_idle(requested);
    p.set_http_idle(requested && !world->web_busy());
  }
  bool prepare_for_standby() override {
    if (world->config.broadcast_before_commit && world->notice_sent_) {
      // After the keepalive hand-over found the driver ready, in the attempt that would enter standby
      world->note("driver: broadcast frames, stay-awake timer started");
      world->start_stay_awake(world->now(), DRIVER_STAY_AWAKE_MS);
    }
    if (world->chance(world->config.vote_change_permille)) {
      // Fault: a service changes its vote while the attempt is prepared; the next preflight sets it again
      world->note("fault: a service vote changed during the preparation");
      world->policy->set_mdns_idle(false);
    }
    if (world->chance(world->config.log_uart_busy_permille)) {
      world->note("fault: the log UART is still sending at the commit");
      world->log_uart_busy_until_ms_ = world->now() + world->config.log_uart_busy_ms;
    }
    return !world->web_busy();
  }
  void standby_cancelled() override {}
  void standby_resumed(const xr806::XR806StandbyResume & /*event*/) override {}
};

static UART_T log_uart;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

/// A logger that prints nothing; it only gives the controller a baud rate for the log UART.
static logger::Logger &sim_logger() {
  static logger::Logger instance(115200);
  instance.set_log_level(ESPHOME_LOG_LEVEL_NONE);
  return instance;
}

World::World(const StandbySimConfig &config) : config(config), rng_(config.seed) {
  world = this;
  sim_ns = real_monotonic_ns() + clock_offset_ns;
  sim_active = true;
  this->start_ms_ = this->now();
  this->last_wake_ms_ = this->start_ms_;
  // The controller only waits for the log UART when a logger with a baud rate exists
  this->previous_logger_ = logger::global_logger;
  if (config.log_uart_busy_permille != 0)
    logger::global_logger = &sim_logger();
  this->policy = std::make_unique<xr806::XR806LowPowerPolicy>();
  this->uart = std::make_unique<SimUart>();
  this->bridge = std::make_unique<Bridge>();
  this->api = std::make_unique<ApiOwner>();
  this->services = std::make_unique<ServicesOwner>();
  for (auto &pin : this->gpio_)
    pin = GPIO_InitParam{GPIOx_Pn_F0_INPUT, 0, GPIO_PULL_NONE};
  this->ha_last_rx_ = this->start_ms_;
  this->api->host_wrote(this->start_ms_);
  this->ha_next_grid_ = this->start_ms_ + 2000 + HA_PING_GRID_MS;
  this->next_broadcast_ = this->after(config.broadcast_mean_ms);
  this->mcu_next_event_ = this->after(config.mcu_event_mean_ms);
  this->mcu_next_deaf_ = this->after(config.mcu_deaf_mean_ms);
  this->next_web_ = this->after(config.web_client_mean_ms);
  this->next_ha_command_ = this->after(config.ha_command_mean_ms);
}

World::~World() {
  logger::global_logger = this->previous_logger_;
  App.scheduler.cancel_interval(&this->tuya, uint32_t{1});
  App.scheduler.call(millis());
  xr806::active_controller = nullptr;
  clock_offset_ns = sim_ns - real_monotonic_ns();
  sim_active = false;
  world = nullptr;
}

void World::note(const char *format, ...) {
  // The trace ends at the first violation, so it shows what led to it
  if (!this->config.collect_trace || !this->result.violations.empty())
    return;
  char text[200];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  char line[240];
  snprintf(line, sizeof(line), "%9.3f s  %s", static_cast<double>(this->now() - this->start_ms_) / 1000.0, text);
  this->result.trace.emplace_back(line);
  if (this->result.trace.size() > TRACE_LINES)
    this->result.trace.erase(this->result.trace.begin());
}

void World::violation(const char *format, ...) {
  char text[200];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  char line[240];
  snprintf(line, sizeof(line), "%9.3f s  %s", static_cast<double>(this->now() - this->start_ms_) / 1000.0, text);
  this->note("VIOLATION: %s", text);
  this->result.violations.emplace_back(line);
}

uint64_t World::after(uint32_t mean_ms) {
  if (mean_ms == 0)
    return NEVER;
  std::exponential_distribution<double> gap(1.0 / mean_ms);
  return this->now() + 1 + static_cast<uint64_t>(gap(this->rng_));
}

void World::ha_received(uint64_t at) {
  if (at <= this->ha_last_rx_)
    return;
  const uint64_t silence = at - this->ha_last_rx_;
  this->result.longest_ha_silence_ms = std::max<uint32_t>(this->result.longest_ha_silence_ms, silence);
  if (silence > SIM_HA_SILENCE_BOUND_MS)
    this->violation("Home Assistant received nothing for %u ms", static_cast<unsigned>(silence));
  this->ha_last_rx_ = at;
}

// ---- The MCU: an HC32 with protocol version 0 and sleep mode 1, as in the TRV16 ---------------------------------
// It asks for sleep after its own activity and sleeps right after asking. Asleep, it hears the UART only after a
// pulse on its wake line. Its own events (a temperature change, a key) pull the module's wake line.
void World::mcu_send(uint64_t at, Frame frame, bool then_sleep) {
  auto pos =
      std::find_if(this->mcu_outbox_.begin(), this->mcu_outbox_.end(), [at](const Outgoing &o) { return o.at > at; });
  this->mcu_outbox_.insert(pos, Outgoing{at, std::move(frame), then_sleep});
}

void World::mcu_plan_sleep(uint64_t at) {
  std::erase_if(this->mcu_outbox_, [](const Outgoing &o) { return o.then_sleep; });
  this->mcu_send(at, {0x00, 0x38, {0x00}}, true);
}

void World::mcu_own_event(uint64_t at) {
  this->mcu_asleep_ = false;
  this->mcu_pulses_seen_ = this->mcu_wake_pin.pulses;
  this->mcu_wake_line_until_ = at + 40;
  this->note("MCU: own event, wake line pulled");
  this->mcu_send(at + 20, {0x00, 0x05, {0x04, 0x01, 0x00, 0x01, 0x00}});
  this->mcu_plan_sleep(at + 170);
}

void World::mcu_handle(const Frame &frame) {
  const uint64_t now = this->now();
  uint64_t done = now;
  switch (frame.command) {
    case 0x01:
      this->mcu_send(now + 20, {0x00, 0x01, bytes(PRODUCT)});
      done = now + 20;
      break;
    case 0x02:
      this->mcu_send(now + 20, {0x00, 0x02, {}});
      this->mcu_send(now + 60, {0x00, 0x05, full_status()});
      done = now + 60;
      break;
    case 0x09: {
      this->mcu_send(now + 20, {0x00, 0x09, {}});
      std::vector<uint8_t> report = frame.payload;
      if (frame.payload.size() == 5 && frame.payload[0] == 106) {
        report.clear();
        for (uint8_t id : TuyaLowPowerSession::REFRESH_DPS)
          report.insert(report.end(), {id, 0x01, 0x00, 0x01, 0x00});
      }
      this->mcu_send(now + 40, {0x00, 0x05, std::move(report)});
      done = now + 40;
      break;
    }
    default:
      // Answers and notices of the module (CMD05, CMD12, CMD38): nothing to send
      if (std::any_of(this->mcu_outbox_.begin(), this->mcu_outbox_.end(),
                      [](const Outgoing &o) { return o.then_sleep; }))
        return;
      break;
  }
  this->mcu_plan_sleep(done + 150);
}

void World::module_bytes(const uint8_t *data, size_t len) {
  const uint64_t now = this->now();
  this->last_uart_activity_ = now;
  // The module writes a frame in pieces: header, payload, checksum
  auto &tx = this->module_tx_;
  tx.insert(tx.end(), data, data + len);
  while (tx.size() >= 7) {
    const size_t size = (tx[4] << 8) | tx[5];
    if (tx[0] != 0x55 || tx[1] != 0xAA) {
      tx.clear();
      this->violation("the module sent bytes that are no frame");
      break;
    }
    if (tx.size() < 7 + size)
      break;
    const Frame frame{tx[2], tx[3], {tx.begin() + 6, tx.begin() + 6 + size}};
    tx.erase(tx.begin(), tx.begin() + 7 + size);
    const uint8_t first = frame.payload.empty() ? 0xFF : frame.payload[0];
    if (frame.command == 0x38 && frame.payload.size() == 2 && frame.payload[1] == 0x00) {
      this->consent_ms_ = now;
      this->notice_sent_ = false;
    }
    if (frame.command == 0x12 && first == 0x01)
      this->notice_sent_ = true;
    const bool deaf = now < this->mcu_deaf_until_;
    bool heard = !deaf;
    if (heard && this->mcu_asleep_) {
      if (this->mcu_wake_pin.pulses != this->mcu_pulses_seen_) {
        this->mcu_asleep_ = false;
        this->note("MCU: woken by the module's wake pulse");
      } else {
        heard = false;
      }
    }
    this->mcu_pulses_seen_ = this->mcu_wake_pin.pulses;
    this->note("module -> MCU: CMD%02X %s%s", frame.command, hex_payload(frame).c_str(),
               heard ? "" : (deaf ? " (MCU does not answer)" : " (MCU asleep, not heard)"));
    if (!heard) {
      if (frame.command == 0x12 && first == 0x00)
        ++this->result.lost_awake_notices;
      continue;
    }
    this->mcu_handle(frame);
  }
}

void World::catch_up(bool main_loop) {
  const uint64_t now = this->now();
  // The MCU
  if (this->mcu_next_deaf_ <= now) {
    this->mcu_deaf_until_ = this->mcu_next_deaf_ + this->config.mcu_deaf_ms;
    this->note("MCU: does not answer for %u ms", static_cast<unsigned>(this->config.mcu_deaf_ms));
    this->mcu_outbox_.clear();
    this->mcu_asleep_ = false;
    // Afterwards it reports and asks for sleep, like after any activity of its own
    this->mcu_next_event_ = std::min(this->mcu_next_event_, this->mcu_deaf_until_);
    this->excuse(this->mcu_deaf_until_ + 45000);
    this->mcu_next_deaf_ = this->after(this->config.mcu_deaf_mean_ms) + this->config.mcu_deaf_ms;
  }
  if (this->mcu_next_event_ <= now && now >= this->mcu_deaf_until_) {
    const uint64_t at = std::max(this->mcu_next_event_, this->mcu_deaf_until_);
    this->mcu_next_event_ = this->after(this->config.mcu_event_mean_ms);
    this->mcu_own_event(at);
  }
  while (!this->mcu_outbox_.empty() && this->mcu_outbox_.front().at <= now) {
    Outgoing out = std::move(this->mcu_outbox_.front());
    this->mcu_outbox_.pop_front();
    const auto raw = encode(out.frame);
    this->uart->rx.insert(this->uart->rx.end(), raw.begin(), raw.end());
    this->last_uart_activity_ = now;
    this->note("MCU -> module: CMD%02X%s", out.frame.command, out.then_sleep ? ", MCU sleeps" : "");
    if (out.then_sleep) {
      this->mcu_asleep_ = true;
      this->mcu_asleep_since_ = now;
      this->mcu_pulses_seen_ = this->mcu_wake_pin.pulses;
    }
  }
  // Broadcast frames after a DTIM beacon start the driver's stay-awake timer
  while (this->next_broadcast_ <= now) {
    this->start_stay_awake(this->next_broadcast_, DRIVER_STAY_AWAKE_MS);
    this->next_broadcast_ = this->after(this->config.broadcast_mean_ms);
  }
  // Home Assistant pings on its 20 s grid when it received nothing for 20 s; the awake host answers at once
  while (this->ha_next_grid_ <= now) {
    if (this->ha_next_grid_ - this->ha_last_rx_ >= HA_PING_GRID_MS) {
      this->note("Home Assistant pings, the host answers");
      this->ha_received(now);
      this->api->host_wrote(now);
      this->api_busy_until_ = now + 2 * TICK_MS;
    }
    this->ha_next_grid_ += HA_PING_GRID_MS;
  }
  if (main_loop && this->next_ha_command_ <= now) {
    this->next_ha_command_ = this->after(this->config.ha_command_mean_ms);
    this->note("Home Assistant switches the heating");
    this->ha_switch_ = !this->ha_switch_;
    this->tuya.set_boolean_datapoint_value(1, this->ha_switch_);
    this->ha_received(now);
    this->api->host_wrote(now);
    this->api_busy_until_ = now + 3 * TICK_MS;
    this->excuse(now + 15000);
  }
  if (this->next_web_ <= now) {
    this->next_web_ = this->after(this->config.web_client_mean_ms);
    this->note("browser connects for %u ms", static_cast<unsigned>(this->config.web_client_ms));
    this->web_busy_until_ = now + this->config.web_client_ms;
    this->excuse(this->web_busy_until_ + 5000);
  }
}

// ---- The SDK's standby call ---------------------------------------------------------------------------------------
int World::standby() {
  this->catch_up();
  const uint64_t entered = this->now();
  if (entered < this->stay_awake_until_) {
    ++this->result.refused_suspends;
    this->consent_ms_ = 0;
    this->note("suspend refused by the WLAN driver: its stay-awake timer runs");
    this->wake_event_ = WAKE_EVENT_WLAN;
    this->advance(5);
    return SUSPEND_REFUSED;
  }
  // The earliest wake: the hardware timer, the MCU's wake line, or data from the network
  uint64_t wake = this->hw_timer_ms_ != 0 ? entered + this->hw_timer_ms_ : NEVER;
  uint32_t event = WAKE_EVENT_TIMER;
  const uint64_t mcu = std::max(this->mcu_next_event_, this->mcu_deaf_until_);
  if (this->mcu_next_event_ != NEVER && mcu < wake) {
    wake = mcu;
    event = WAKE_EVENT_GPIO;
  }
  // Home Assistant's ping: the first point of its grid that is 20 s after the last frame it received
  uint64_t grid = this->ha_next_grid_;
  while (grid < wake) {
    const uint64_t last_rx = std::max(this->ha_last_rx_, this->api->last_firmware_frame(grid));
    if (grid - last_rx >= HA_PING_GRID_MS)
      break;
    grid += HA_PING_GRID_MS;
  }
  for (const uint64_t at : {grid, this->next_ha_command_, this->next_web_}) {
    if (at < wake) {
      wake = at;
      event = WAKE_EVENT_WLAN;
    }
  }
  if (wake == NEVER) {
    this->violation("standby without any wake source");
    wake = entered + 1000;
  }
  ++this->result.standbys;
  if (this->consent_ms_ != 0) {
    const uint64_t took = entered - this->consent_ms_;
    this->result.longest_consent_to_standby_ms = std::max<uint32_t>(this->result.longest_consent_to_standby_ms, took);
    if (took > SIM_CONSENT_BOUND_MS && this->excuse_until_ < this->consent_ms_)
      this->violation("standby %u ms after the MCU's consent", static_cast<unsigned>(took));
    this->consent_ms_ = 0;
  }
  // Frames the MCU sends meanwhile are lost: the UART is off
  if (!this->mcu_outbox_.empty() && this->mcu_outbox_.front().at < wake) {
    for (const auto &out : this->mcu_outbox_) {
      if (out.then_sleep && out.at < wake) {
        this->mcu_asleep_ = true;
        this->mcu_asleep_since_ = out.at;
      }
    }
    std::erase_if(this->mcu_outbox_, [wake](const Outgoing &o) { return o.at < wake; });
  }
  this->note("standby for %.1f s, wake by %s", static_cast<double>(wake - entered) / 1000.0,
             event == WAKE_EVENT_TIMER ? "the timer" : (event == WAKE_EVENT_GPIO ? "the MCU" : "the network"));
  if (event == WAKE_EVENT_GPIO) {
    this->mcu_next_event_ = NEVER;
    this->mcu_own_event(wake);
  }
  sim_ns = static_cast<int64_t>(wake + 30) * 1000000;  // the resume takes a moment
  if (event == WAKE_EVENT_GPIO)
    this->mcu_next_event_ = this->after(this->config.mcu_event_mean_ms);
  this->wake_event_ = event;
  this->last_wake_ms_ = this->now();
  this->awake_flagged_ = false;
  ++this->wakes_;
  if (this->config.stay_awake_after_wake_ms != 0)
    this->start_stay_awake(this->now(), this->config.stay_awake_after_wake_ms);
  if (this->config.roam_scan_every_wakes != 0 && this->wakes_ % this->config.roam_scan_every_wakes == 0) {
    this->note("driver: roam scan");
    this->start_stay_awake(this->now() + 3000, this->config.roam_scan_ms);
  }
  // Broadcasts during the standby are over
  if (this->next_broadcast_ != NEVER && this->next_broadcast_ < this->now())
    this->next_broadcast_ = this->after(this->config.broadcast_mean_ms);
  // The grid goes on; a ping that woke the module is answered by the host when the keepalive is taken back
  while (this->ha_next_grid_ <= wake)
    this->ha_next_grid_ += HA_PING_GRID_MS;
  return 0;
}

void World::check_invariants_() {
  const uint64_t now = this->now();
  if (this->controller.is_failed() && !this->result.controller_failed) {
    this->result.controller_failed = true;
    this->violation("the standby controller gave up for good");
  }
  if (!this->mcu_asleep_ || now < this->mcu_deaf_until_)
    return;
  // Awake while the MCU sleeps and nothing on the network explains it
  const uint64_t since = std::max({this->last_wake_ms_, this->mcu_asleep_since_, this->excuse_until_});
  if (now <= since)
    return;
  const uint64_t awake = now - since;
  this->result.longest_awake_ms = std::max<uint32_t>(this->result.longest_awake_ms, awake);
  if (awake > SIM_AWAKE_BOUND_MS && !this->awake_flagged_) {
    this->awake_flagged_ = true;
    this->violation("awake for more than %u ms while the MCU sleeps", static_cast<unsigned>(SIM_AWAKE_BOUND_MS));
  }
}

StandbySimResult World::run() {
  auto &c = this->controller;
  c.set_wake_after_ms(this->config.wake_after_ms);
  c.set_quiet_ms(this->config.quiet_ms);
  c.set_min_awake_ms(this->config.min_awake_ms);
  c.set_external_sync_required(true);
  c.set_require_uart_participant(true);
  c.set_stay_connected(true);
  c.setup();
  // The order of the device: the MCU bridge registers at setup priority DATA, the network owners later
  this->policy->require_external_mcu(true);
  c.register_participant(this->bridge.get());
  c.register_participant(this->services.get());
  c.register_participant(this->api.get());
  this->policy->set_api_idle(false);

  this->tuya.set_uart_parent(this->uart.get());
  this->tuya.set_low_power_host(this->bridge.get());
  { LoopBlockingGuard guard{nullptr, nullptr, millis()}; }
  this->tuya.setup();

  const uint64_t end = this->start_ms_ + this->config.duration_ms;
  while (this->now() < end) {
    this->advance(TICK_MS, true);
    { LoopBlockingGuard guard{nullptr, nullptr, millis()}; }
    App.scheduler.call(millis());
    // Model of the UART owner's vote: idle once nothing was sent or received for a moment
    this->policy->set_uart_idle(this->uart->rx.empty() && this->now() - this->last_uart_activity_ >= 2 * TICK_MS);
    this->tuya.loop();
    c.loop();
    this->check_invariants_();
  }
  return std::move(this->result);
}

}  // namespace

std::string StandbySimResult::describe(bool with_trace) const {
  std::string text;
  char line[200];
  snprintf(line, sizeof(line),
           "standbys %u, refused %u, cancelled after notice %u, CMD12/00 not heard %u, last-moment waits %u\n"
           "longest: awake %u ms, consent to standby %u ms, Home Assistant silence %u ms\n",
           this->standbys, this->refused_suspends, this->cancelled_after_notice, this->lost_awake_notices,
           this->last_moment_waits, this->longest_awake_ms, this->longest_consent_to_standby_ms,
           this->longest_ha_silence_ms);
  text += line;
  for (const auto &v : this->violations)
    text += "VIOLATION " + v + "\n";
  if (with_trace) {
    for (const auto &t : this->trace)
      text += "  " + t + "\n";
  }
  return text;
}

StandbySimResult run_standby_sim(const StandbySimConfig &config) {
  World w(config);
  return w.run();
}

}  // namespace esphome::tuya::testing

// ---- What the device code calls: the keepalive hooks and the SDK ---------------------------------------------
namespace esphome::xr806 {

using esphome::tuya::testing::world;

XR806LowPowerPolicy &lowpower_policy() { return *world->policy; }

// As keepalive_offload_wait_for_driver() in api_keepalive_offload.cpp, without its wlan_unusable() check
void keepalive_offload_wait_for_driver() {
  static constexpr uint16_t MAX_WAIT_MS = 400;
  static constexpr uint16_t STEP_MS = 10;
  uint16_t waited = 0;
  while (waited < MAX_WAIT_MS && wlan_driver_stay_awake()) {
    delay(STEP_MS);
    waited += STEP_MS;
  }
  if (waited != 0) {
    ++world->result.last_moment_waits;
    world->note("standby waited %u ms at the last moment for the driver's timer", waited);
  }
}

// As keepalive_offload_postpone_for_driver() of commit 5e0ec8e17
bool keepalive_offload_postpone_for_driver() {
  static constexpr uint8_t MAX_POSTPONES = 3;
  if (world->postpones >= MAX_POSTPONES || !wlan_driver_stay_awake()) {
    world->postpones = 0;
    return false;
  }
  ++world->postpones;
  world->note("standby postponed: the driver's stay-awake timer runs");
  return true;
}

bool keepalive_offload_planned_wake() { return world->api->planned_wake(); }
bool wlan_fw_recover_after_hang() { return false; }

}  // namespace esphome::xr806

using esphome::tuya::testing::log_uart;
using esphome::tuya::testing::world;

extern "C" {

char xr_drv_common[0x400];

int xr_msg_mib_read(void * /*hw_priv*/, uint16_t /*mib_id*/, void * /*buf*/, size_t /*buf_size*/, size_t /*arg_size*/) {
  return -1;
}

int OS_TimerIsActive(OS_Timer_t * /*timer*/) { return world != nullptr && world->driver_stay_awake() ? 1 : 0; }

void HAL_GPIO_Init(GPIO_Port /*port*/, GPIO_Pin pin, const GPIO_InitParam *param) { world->gpio(pin) = *param; }
void HAL_GPIO_GetConfig(GPIO_Port /*port*/, GPIO_Pin pin, GPIO_InitParam *param) { *param = world->gpio(pin); }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_Port /*port*/, GPIO_Pin /*pin*/) {
  // The MCU pulls its wake line low
  return world->mcu_wake_line_active() ? GPIO_PIN_LOW : GPIO_PIN_HIGH;
}

void HAL_PRCM_SetWakeupDebClk0(uint32_t /*value*/) {}
void HAL_PRCM_SetWakeupIOxDebSrc(uint32_t /*io*/, uint32_t /*source*/) {}
void HAL_PRCM_SetWakeupIOxDebounce(uint32_t /*io*/, uint32_t /*value*/) {}

uint64_t HAL_RTC_GetFreeRunTime(void) { return world->now() * 1000; }

int32_t HAL_Wakeup_SetTimer_mS(uint32_t ms) {
  world->set_hw_timer(ms);
  return 0;
}
int32_t HAL_Wakeup_ClrTimer(void) {
  world->clear_hw_timer();
  return 0;
}
void HAL_Wakeup_SetIO(uint32_t /*io*/, WKUPIO_WK_MODE /*mode*/, uint32_t /*pull*/) {}
void HAL_Wakeup_ClrIO(uint32_t /*io*/) {}
int32_t HAL_Wakeup_CheckIOMode(void) { return 1; }
void HAL_Wakeup_SetEvent(uint32_t /*event*/) {}
uint32_t HAL_Wakeup_GetEvent(void) { return world->wake_event(); }

UART_T *HAL_UART_GetInstance(UART_ID /*id*/) {
  log_uart.LINE_STATUS = world->log_uart_busy() ? 0 : UART_TX_EMPTY_BIT;
  return &log_uart;
}

int pm_enter_mode_timeout(enum suspend_state_t /*state*/, uint32_t /*timeout_ms*/) { return world->standby(); }
void pm_set_debug_mask(uint16_t /*mask*/) {}

// The clock of the whole test program; see "Simulated time" above.
int clock_gettime(clockid_t id, struct timespec *ts) noexcept {
  using namespace esphome::tuya::testing;
  if (id != CLOCK_MONOTONIC)
    return static_cast<int>(syscall(SYS_clock_gettime, id, ts));
  if (sim_active && world != nullptr && world->log_uart_busy()) {
    // The controller waits for the log UART in a loop that only reads the clock and the status register, so
    // both have to move there
    sim_ns += 1000000;
    log_uart.LINE_STATUS = world->log_uart_busy() ? 0 : UART_TX_EMPTY_BIT;
  }
  const int64_t ns = sim_active ? sim_ns : real_monotonic_ns() + clock_offset_ns;
  ts->tv_sec = ns / 1000000000LL;
  ts->tv_nsec = ns % 1000000000LL;
  return 0;
}

int nanosleep(const struct timespec *request, struct timespec *remaining) {
  using namespace esphome::tuya::testing;
  if (!sim_active)
    return static_cast<int>(syscall(SYS_nanosleep, request, remaining));
  sim_ns += static_cast<int64_t>(request->tv_sec) * 1000000000LL + request->tv_nsec;
  if (world != nullptr)
    world->catch_up();
  return 0;
}

}  // extern "C"

#pragma once

#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER

#include <algorithm>
#include <array>
#include <bitset>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <utility>

#include "tuya_low_power_host.h"
#include "tuya_low_power_sleep_window.h"
#include "tuya_low_power_standby_state.h"
#include "tuya_low_power_uart_errors.h"
#include "tuya_uart.h"
#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD
#include "tuya_low_power_autobaud.h"
#endif

namespace esphome::tuya {

static constexpr uint8_t LP_CMD_PRODUCT = 0x01;   // Product info
static constexpr uint8_t LP_CMD_NETWORK = 0x02;   // Network state; version 3: working mode
static constexpr uint8_t LP_CMD_V3_WRITE = 0x06;  // Version 0: the MCU's local time query, which waits for nothing
static constexpr uint8_t LP_CMD_V3_REPORT = 0x07;
static constexpr uint8_t LP_CMD_V3_QUERY = 0x08;
static constexpr uint8_t LP_CMD_WRITE = 0x09;  // Version 0

/// Whether the MCU's state is known and it takes a write; its report series has no end marker, so it ends when quiet.
class TuyaLowPowerSession {
 public:
  static constexpr uint32_t QUIET_MS = 500;
  static constexpr uint32_t REPORT_TIMEOUT_MS = 12000;
  static constexpr uint32_t ACK_TIMEOUT_MS = 1500;
  enum class Event : uint8_t { EVENT_NONE, EVENT_SYNCHRONIZED, EVENT_TIMED_OUT };
  void product_received() { this->product_ = true; }
  bool has_product() const { return this->product_; }
  bool synchronized() const { return this->synced_; }
  bool faulted() const { return this->fault_; }
  bool busy() const { return this->status_pending_ || this->write_pending_; }
  bool ready() const { return this->product_ && this->synced_ && !this->fault_ && !this->busy(); }
  bool quiet(uint32_t now) const { return now - this->last_report_ms_ >= QUIET_MS; }

  void reset_status() {  // The MCU or the network changed: the known state is no longer current
    this->synced_ = false;
    this->status_pending_ = false;
    this->write_pending_ = false;
  }

  /// The module asked for the full state (version 0: online status, version 3: CMD08); its report series follows.
  void begin_full_status(uint32_t now, bool keep_synced = false) {  // keep_synced: a poll keeps the known state
    this->synced_ = this->synced_ && keep_synced;
    this->status_pending_ = true;
    this->reported_ = false;
    this->started_ms_ = now;
  }

  void begin_write(uint32_t now) {  // A CMD09 was sent; it ends after the MCU's ACK and the reports that follow
    this->write_pending_ = true;
    this->acked_ = false;
    this->started_ms_ = now;
  }

  void write_ack(uint32_t now) {
    if (!this->write_pending_)
      return;
    this->acked_ = true;
    this->last_report_ms_ = now;
  }

  void observe_report(uint32_t now) {
    this->reported_ = true;
    this->last_report_ms_ = now;
  }

  Event update(uint32_t now) {  // Ends when quiet; initial synchronization and writes fault on timeout
    if (this->status_pending_) {
      if (this->reported_ && now - this->last_report_ms_ >= QUIET_MS) {
        this->status_pending_ = false;
        this->synced_ = true;
        this->fault_ = false;
        return Event::EVENT_SYNCHRONIZED;
      }
      if (now - this->started_ms_ >= (this->synced_ && !this->reported_ ? ACK_TIMEOUT_MS : REPORT_TIMEOUT_MS)) {
        this->status_pending_ = false;  // An unanswered poll of a synchronized MCU keeps its state, writes go on
        if (!this->synced_) {
          this->command_timeout();
          return Event::EVENT_TIMED_OUT;
        }
      }
    } else if (this->write_pending_) {
      if (this->acked_ && now - this->last_report_ms_ >= QUIET_MS) {
        this->write_pending_ = false;
      } else if (now - this->started_ms_ >= REPORT_TIMEOUT_MS) {
        this->command_timeout();
        return Event::EVENT_TIMED_OUT;
      }
    }
    return Event::EVENT_NONE;
  }

  void command_timeout() {  // No answer to a command: the state is unknown until the next full status
    this->reset_status();
    this->fault_ = true;
  }

 protected:
  uint32_t started_ms_{0};
  uint32_t last_report_ms_{0};
  bool product_{false};
  bool synced_{false};
  bool fault_{false};
  bool status_pending_{false};
  bool reported_{false};
  bool write_pending_{false};
  bool acked_{false};
};

// The one MCU command waiting for its answer; after an ACK timeout none goes out until a product query is answered.
class TuyaLowPowerWireTransaction {
 public:
  static constexpr uint32_t ACK_TIMEOUT_MS = TuyaLowPowerSession::ACK_TIMEOUT_MS;
  static bool waits(uint8_t command) {
    return command == LP_CMD_PRODUCT || command == LP_CMD_NETWORK || command == LP_CMD_V3_WRITE ||
           command == LP_CMD_V3_QUERY || command == LP_CMD_WRITE;
  }

  bool begin(uint8_t command, uint32_t now, uint8_t datapoint = 0) {
    if (this->active_ || this->faulted_ || !waits(command))
      return false;
    this->command_ = command;
    this->datapoint_ = datapoint;
    this->active_ = true;
    this->started_ms_ = now;
    return true;
  }

  /// Whether this frame answers the waiting command; for a version-3 write only a CMD07 with its datapoint does.
  bool accepts(uint8_t command, const uint8_t *data, size_t len, bool v3) const {
    if (!this->active_)
      return false;
    if (this->command_ == LP_CMD_V3_WRITE || this->command_ == LP_CMD_V3_QUERY) {
      return command == LP_CMD_V3_REPORT && len >= 4 &&
             (this->command_ == LP_CMD_V3_QUERY || report_has_datapoint(data, len, this->datapoint_));
    }
    if (command == LP_CMD_NETWORK)
      return this->command_ == LP_CMD_NETWORK && (len == 0 || (v3 && len == 2));
    return command == this->command_ && (command == LP_CMD_PRODUCT) == (len != 0);
  }

  bool complete(uint8_t command, const uint8_t *data, size_t len, bool v3) {
    if (!this->accepts(command, data, len, v3))
      return false;
    this->active_ = false;
    return true;
  }

  bool overdue(uint32_t now) const { return this->active_ && now - this->started_ms_ >= ACK_TIMEOUT_MS; }

  bool expire(uint32_t now) {
    if (!this->overdue(now))
      return false;
    this->transport_fault();
    return true;
  }

  /// A version-3 write or query without its CMD07 report: a late report carries its own values, so no quarantine.
  bool abandon_report(uint32_t now) {
    if (!this->overdue(now) || (this->command_ != LP_CMD_V3_WRITE && this->command_ != LP_CMD_V3_QUERY))
      return false;
    this->active_ = false;
    return true;
  }

  /// A version-0 MCU fell asleep before it answered the network state (CMD02), which is sent again.
  bool abandon_network() {
    if (!this->active_ || this->command_ != LP_CMD_NETWORK)
      return false;
    this->active_ = false;
    return true;
  }

  void transport_fault() {
    this->active_ = false;
    this->faulted_ = true;
  }

  void recovered() {  // The MCU answered a product query again
    if (!this->active_)
      this->faulted_ = false;
  }
  bool active() const { return this->active_; }
  bool faulted() const { return this->faulted_; }
  bool idle() const { return !this->active_ && !this->faulted_; }
  uint8_t command() const { return this->command_; }  // The waiting command, valid while active()

 protected:
  uint32_t started_ms_{0};
  uint8_t command_{0};
  uint8_t datapoint_{0};  // Of a waiting write
  bool active_{false};
  bool faulted_{false};
};

struct TuyaLowPowerProductInfo {  // The product info (CMD01) fields low_power needs, parsed strictly without JSON
  static constexpr size_t FIELD_SIZE = 49;  // Product fields are at most 48 characters; one more for the terminator.
  static constexpr size_t LEGACY_PID_SIZE = 16;

  std::array<char, FIELD_SIZE> pid{};
  std::array<char, FIELD_SIZE> version{};
  int wake_gpio{-1};      // wk: the MCU's wake line to the module, in the pin numbers of the original module
  int mcu_wake_gpio{-1};  // mwk: the module's wake line to the MCU, same numbering
  int sleep_mode{-1};     // sm: 0 hibernation, 1 standby on the MCU's CMD38, 2 standby offered by the module (0x91)
  // mwkpt: length of the wake pulse to the MCU. The original module firmware uses 50 ms when the MCU
  // does not report it and limits a reported value to 5..200 ms.
  uint8_t mcu_wake_pulse_ms{50};
  // mwkp: active level of the wake line to the MCU; the original module firmware defaults to low.
  bool mcu_wake_active_high{false};

  /// Index of the value after `"key":` in s[0..len), or len if the key is missing or malformed.
  static size_t find_key(const char *s, size_t len, const char *key) {
    const size_t key_len = std::strlen(key);
    for (size_t pos = 0; pos + key_len + 2 <= len; ++pos) {
      if (s[pos] != '"' || s[pos + key_len + 1] != '"' || std::memcmp(s + pos + 1, key, key_len) != 0)
        continue;
      size_t i = pos + key_len + 2;
      while (i < len && (s[i] == ' ' || s[i] == '\t'))
        ++i;
      if (i >= len || s[i] != ':')
        continue;  // A string value equal to the key, not the key itself
      ++i;
      while (i < len && (s[i] == ' ' || s[i] == '\t'))
        ++i;
      return i;
    }
    return len;
  }

  static bool get_string(const char *s, size_t len, const char *key, std::array<char, FIELD_SIZE> &value) {
    size_t i = find_key(s, len, key);
    if (i >= len || s[i] != '"')
      return false;
    ++i;
    const size_t begin = i;
    while (i < len && s[i] != '"') {
      if (s[i] == '\\' || static_cast<unsigned char>(s[i]) < 32)
        return false;  // No escape sequences in the product fields.
      ++i;
    }
    if (i >= len || i == begin || i - begin >= FIELD_SIZE)
      return false;
    std::memcpy(value.data(), s + begin, i - begin);
    value[i - begin] = '\0';
    return true;
  }

  static bool get_integer(const char *s, size_t len, const char *key, int &value) {
    size_t i = find_key(s, len, key);
    if (i >= len || !std::isdigit(static_cast<unsigned char>(s[i])))
      return false;
    unsigned n = 0;
    while (i < len && std::isdigit(static_cast<unsigned char>(s[i]))) {
      n = 10 * n + static_cast<unsigned>(s[i++] - '0');
      if (n > 255)
        n = 256;  // Saturated: parse() clamps the value
    }
    value = static_cast<int>(n);
    return true;
  }

  bool parse(const uint8_t *data, size_t len) {
    *this = {};
    if (data == nullptr || len < 12)
      return false;
    const char *s = reinterpret_cast<const char *>(data);
    if (s[0] != '{') {
      // Older MCU firmware sends the 16 characters of the product ID and then the version, without JSON
      if (len <= LEGACY_PID_SIZE || len - LEGACY_PID_SIZE >= FIELD_SIZE ||
          !std::all_of(s, s + len, [](char c) { return std::isgraph(static_cast<unsigned char>(c)) != 0; }))
        return false;
      std::memcpy(this->pid.data(), s, LEGACY_PID_SIZE);
      std::memcpy(this->version.data(), s + LEGACY_PID_SIZE, len - LEGACY_PID_SIZE);
      return true;
    }
    if (s[len - 1] != '}')
      return false;
    // Like the original module firmware, only p and v are required; MCU firmware versions differ in the rest.
    if (!get_string(s, len, "p", this->pid) || !get_string(s, len, "v", this->version)) {
      *this = {};
      return false;
    }
    // Without wk or sm standby is refused: it needs a known sleep mode and a matching wake line.
    (void) get_integer(s, len, "wk", wake_gpio);
    (void) get_integer(s, len, "mwk", mcu_wake_gpio);
    if (get_integer(s, len, "sm", sleep_mode) && sleep_mode > 2)
      sleep_mode = -1;
    int level = 0;
    if (get_integer(s, len, "mwkp", level))
      mcu_wake_active_high = level == 1;
    int pulse_ms = 0;
    if (get_integer(s, len, "mwkpt", pulse_ms))
      this->mcu_wake_pulse_ms = pulse_ms < 5 ? 5 : (pulse_ms > 200 ? 200 : static_cast<uint8_t>(pulse_ms));
    return true;
  }
};

constexpr auto LP_WRITE_CMD = static_cast<TuyaCommandType>(LP_CMD_WRITE);  // Queued; version 3 sends CMD06

/// Tuya MCU controller for battery devices whose MCU wakes the module, reports and asks it to sleep (frame version 0/3)
class TuyaLowPowerUART final : public TuyaUARTTransport {
 public:
  TuyaLowPowerUART() : TuyaUARTTransport(LP_WRITE_CMD) {}
  void setup() override;
  void loop() override;
  void dump_config() override;
  void set_mcu_wake_pin(GPIOPin *pin) { this->mcu_wake_pin_ = pin; }
#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD
  void enable_auto_baud() { this->lp_autobaud_.enable(); }
#endif

  /// Called once after boot, when the MCU's state is known and it takes writes.
  template<typename F> void add_on_mcu_ready_callback(F &&callback) {
    this->mcu_ready_callback_.add(std::forward<F>(callback));
  }

  /// Connects the platform's power management; call before setup(). The calls below follow the contract in
  /// tuya_low_power_host.h and run on the main loop thread.
  void set_low_power_host(TuyaLowPowerHost *host) { this->lp_host_ = host; }
  /// The version from the MCU's product info, empty before it arrived.
  const char *low_power_mcu_version() const { return this->lp_product_.version.data(); }
  /// Asks the MCU for its full state again: version 3 with the status query (CMD08), version 0 by setting DP106,
  /// which the HC32 firmware answers with all datapoints. False while the MCU state is not synchronized.
  bool request_low_power_refresh();
  /// True when the module may enter standby now. Returns false once on purpose right after it sent CMD12/01. After
  /// every false return, call low_power_standby_cancelled() and try again later.
  bool low_power_prepare_for_standby();
  /// The standby attempt was not made; tells the MCU that the module stays awake when it was told otherwise.
  void low_power_standby_cancelled();
  /// After a standby: expected_source is true when one of the configured wake sources woke the module, wake_gpio
  /// when the MCU's wake line did. The platform clears its own standby request itself.
  void low_power_standby_resumed(bool expected_source, bool wake_gpio, bool wake_timer = false);
  /// Sends an MCU firmware image with the Tuya MCU update commands. The image must stay valid until the update
  /// ends: the module restarts after the transfer, or logs the failure. Datapoint writes are refused meanwhile.
  /// False when the MCU is not identified yet or an update is running.
  bool low_power_update_mcu(const uint8_t *image, size_t size);

 protected:
  void dump_mcu_config_();
  void handle_command(uint8_t command, uint8_t version, const uint8_t *buffer, size_t len) override;
  void datapoint_reported(uint8_t datapoint_id) override;
  bool accepts_frame_version(uint8_t version) const override;
  void frame_received() override { this->on_low_power_rx_byte_(); }
  bool head_on_wire() const override { return false; }  // A command leaves the queue when it is sent
  void process_command_queue() override;
  bool datapoint_write_waits(uint8_t datapoint_id) const override;
  void send_datapoint_write(uint8_t datapoint_id, TuyaDatapointType datapoint_type, const uint8_t *data, size_t len,
                            bool forced) override;

  void write_dropped(uint8_t datapoint_id) override {
    if (this->lp_session_.synchronized()) {
      TuyaUARTTransport::write_dropped(datapoint_id);
    } else {
      this->lp_unreported_writes_.set(datapoint_id);  // Restored when the resync does not report it
    }
  }

  void handle_low_power_command_(uint8_t command, uint8_t version, const uint8_t *data, size_t len);
  void parse_low_power_datapoints_(const uint8_t *data, size_t len) {
    // After an MCU restart the reports would overwrite the values the children saved, so they restore them first
    if (this->init_state_ == TuyaInitState::INIT_DATAPOINT && this->lp_mcu_ready_ &&
        !std::exchange(this->lp_children_set_up_, true))
      this->mark_initialized_();
    this->parse_datapoints_(data, len);
  }

  void send_low_power_raw_command_(const TuyaCommand &command);
  // tail: more payload after data, so a large packet needs no buffer of its own
  void send_low_power_direct_(uint8_t command, const uint8_t *data, size_t len, const uint8_t *tail = nullptr,
                              size_t tail_len = 0);

  // The list lives on the stack, so short replies need no heap
  void send_low_power_direct_(uint8_t command, std::initializer_list<uint8_t> payload) {
    this->send_low_power_direct_(command, payload.begin(), payload.size());
  }

  void send_low_power_time_(uint8_t command);
  void send_low_power_network_();
  void send_low_power_product_query_(bool direct_probe);
  void poll_low_power_product_probe_();
  void send_product_query_now_(bool direct_probe);
  void begin_mcu_wake_pulse_();
  bool mcu_wake_pulse_running_();
  void poll_low_power_v3_status_();
  void begin_low_power_product_retry_(uint32_t now);
  void poll_low_power_product_recovery_();
  void finish_low_power_sync_();
  /// False for a write the MCU must not get; asks for the product info again when the write may change its sleep
  /// mode.
  bool check_low_power_write_(uint8_t datapoint_id, TuyaDatapointType datapoint_type, const uint8_t *data, size_t len);
  /// True when the MCU UART counted new RX errors: the link is resynchronized as after an ACK timeout.
  bool check_low_power_uart_rx_errors_();
  uint32_t low_power_uart_rx_error_count_() const {
    return this->lp_host_ != nullptr ? this->lp_host_->uart_rx_error_count() : 0;
  }

  // The sleep handshake, in tuya_low_power_sleep.cpp
  void setup_low_power_sleep_();
  void poll_low_power_sleep_();
  void on_low_power_rx_byte_();
  void on_low_power_frame_(uint8_t command, const uint8_t *data, size_t len);
  void stop_low_power_sleep_();
  void preempt_low_power_sleep_();
  bool low_power_network_held_() const;
  void configure_low_power_wake_lines_();
  void handle_low_power_sleep_request_(const uint8_t *data, size_t len);
  void handle_low_power_v3_sleep_(const uint8_t *data, size_t len);
  void poll_low_power_v3_sleep_();
  const LogString *low_power_sleep_blocker_(bool in_frame_handler = false) const;
  const LogString *low_power_link_blocker_(bool in_frame_handler = false) const;
  void log_low_power_sleep_blocker_(const LogString *blocker);
  const LogString *low_power_standby_blocker_() const;
  bool low_power_recovery_sleep_() const;
  void update_low_power_sleep_lock_();
  bool flush_low_power_();
  void fail_low_power_transport_(const LogString *reason);
  uint8_t grant_low_power_sleep_(bool in_frame_handler);
  void send_low_power_consent_(uint8_t command, uint8_t subcommand);
  void poll_low_power_sleep_preflight_();
  void cancel_low_power_preflight_(bool notify_mcu);
  void poll_low_power_deferred_sleep_();
  void cancel_low_power_standby_();
  void send_low_power_awake_notification_();
  void send_low_power_awake_frame_();
  // The MCU firmware update, in tuya_low_power_update.cpp
  bool low_power_mcu_updating_() const { return this->lp_update_ != McuUpdate::MCU_UPDATE_IDLE; }
  void poll_low_power_mcu_update_();
  /// True when the frame belonged to the running update
  bool handle_low_power_mcu_update_(uint8_t command, const uint8_t *data, size_t len);
  void send_low_power_update_packet_();
  void fail_low_power_mcu_update_(const LogString *reason);
  // auto_baud, in tuya_low_power_autobaud.cpp; without it the rate is fixed and these do nothing.
  // start: true when the scan sends the product query. poll: false until the rate is found, so nothing else is
  // sent. probe_sent: a CMD01 went out. frame: false for a frame the scan took, which is not handled further.
#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD
  bool low_power_autobaud_searching_() const { return this->lp_autobaud_.searching(); }
  bool start_low_power_autobaud_();
  bool poll_low_power_autobaud_();
  bool set_low_power_baud_rate_(uint32_t baud);
  void low_power_autobaud_probe_sent_();
  bool low_power_autobaud_frame_(uint8_t command, const uint8_t *buffer, size_t len);
  void dump_low_power_autobaud_();
#else
  bool low_power_autobaud_searching_() const { return false; }
  bool start_low_power_autobaud_() { return false; }
  bool poll_low_power_autobaud_() { return true; }
  void low_power_autobaud_probe_sent_() {}
  bool low_power_autobaud_frame_(uint8_t /*command*/, const uint8_t * /*buffer*/, size_t /*len*/) { return true; }
  void dump_low_power_autobaud_() {}
#endif

  GPIOPin *mcu_wake_pin_{nullptr};
  TuyaLowPowerSession lp_session_{};
  TuyaLowPowerWireTransaction lp_wire_{};
  TuyaLowPowerProductInfo lp_product_{};
  TuyaLowPowerUartErrors lp_uart_rx_errors_{};
  TuyaLowPowerSleepWindow lp_sleep_window_{};
  CallbackManager<void()> mcu_ready_callback_{};
#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD
  TuyaLowPowerAutoBaud lp_autobaud_{};
#endif
  uint32_t lp_product_retry_at_{0};
  uint32_t lp_product_probe_ms_{0};  // Last product query of a recovery
  uint32_t lp_v3_last_poll_ms_{0};   // Last full status query (CMD08)
  uint32_t lp_v3_last_query_ms_{0};  // Last CMD06/CMD08 or wake pulse: the CMD07 after it is a reply
  uint32_t lp_mcu_wake_pulse_until_{0};
  uint32_t lp_mcu_woken_ms_{0};  // End of the last wake pulse
  uint32_t lp_mcu_heard_ms_{0};  // Last valid frame from the MCU
  uint32_t lp_write_sent_ms_{0};
  std::bitset<256> lp_unreported_writes_;  // Given up REPORT_TIMEOUT_MS after the last write was sent, once in sync
  enum class ProductProbe : uint8_t { PRODUCT_PROBE_NONE, PRODUCT_PROBE_QUEUED, PRODUCT_PROBE_DIRECT };
  ProductProbe lp_probe_pending_{ProductProbe::PRODUCT_PROBE_NONE};  // A product query waiting for the wake pulse
  uint8_t lp_product_retries_{0};                                    // Fast CMD01 retries left before the slow ones
  uint8_t lp_network_status_{0xFF};
  bool lp_product_retry_active_{false};
  bool lp_v3_{false};  // Frame version 3: status via CMD08/CMD07, writes via CMD06
  bool lp_v3_mode_acked_{false};
  const uint8_t *lp_update_image_{nullptr};
  uint32_t lp_update_size_{0};
  uint32_t lp_update_offset_{0};
  uint32_t lp_update_sent_ms_{0};
  uint16_t lp_update_packet_{256};
  uint16_t lp_update_chunk_{0};
  enum class McuUpdate : uint8_t {
    MCU_UPDATE_IDLE,
    MCU_UPDATE_START_PENDING,
    MCU_UPDATE_START_SENT,
    MCU_UPDATE_ERASE_WAIT,
    MCU_UPDATE_SEND_PACKET,
    MCU_UPDATE_PACKET_SENT,
    MCU_UPDATE_FINAL_SENT,
  };
  McuUpdate lp_update_{McuUpdate::MCU_UPDATE_IDLE};
  uint8_t lp_update_retries_{0};
  uint8_t lp_update_percent_{0};
  bool lp_v3_pushes_{false};      // The MCU sent a report nobody asked for, so the status poll is not needed
  bool lp_v3_late_reply_{false};  // A CMD06/CMD08 was given up on: the next CMD07 may be its late answer
  bool lp_mcu_wake_pulse_active_{false};
  bool lp_mcu_ready_{false};        // on_mcu_ready ran
  bool lp_children_set_up_{false};  // The children's on-initialized callbacks ran for this sync
  int8_t lp_wake_input_{-1};        // wk in the host's pin numbering
  TuyaLowPowerHost *lp_host_{nullptr};
  // Why sleep was last refused, nullptr when allowed; logged when it changes
  const LogString *lp_sleep_blocked_{nullptr};
  uint32_t lp_wake_guard_ms_{0};  // A wake or a new network state; no sleep for LP_WAKE_GUARD_MS after it
  uint32_t lp_cmd38_preflight_ms_{0};
  uint32_t lp_cmd38_cooldown_ms_{0};  // Last busy answer for a cancelled preflight
  uint32_t lp_cmd38_retry_ms_{0};     // Last deferred grant that had to stop the network services
  uint32_t lp_v3_offer_ms_{0};
  uint32_t lp_idle_since_ms_{0};  // Last byte in either direction
  TuyaLowPowerStandbyState lp_standby_{};
  // Network services are being stopped before a sleep request is answered
  bool lp_cmd38_pending_ : 1 {false};
  // A version-0 MCU asked for sleep and was told busy; it does not ask again until its next activity
  bool lp_cmd38_deferred_ : 1 {false};
  bool lp_mcu_wake_fresh_ : 1 {false};  // The last wake pulse is not answered yet
  bool lp_awake_notification_pending_ : 1 {false};
  bool lp_v3_offer_pending_ : 1 {false};
  bool lp_wake_lines_configured_ : 1 {false};
  // The wake output belongs to the host, not to the configuration
  bool lp_mcu_wake_from_host_ : 1 {false};
  HighFrequencyLoopRequester lp_high_freq_;  // While a wake pulse runs, so it ends on time
};

}  // namespace esphome::tuya

#endif  // USE_TUYA_LOW_POWER

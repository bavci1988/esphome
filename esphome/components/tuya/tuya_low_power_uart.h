#pragma once

#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER

#include <bitset>
#include <initializer_list>

#include "tuya_low_power.h"
#include "tuya_low_power_host.h"
#include "tuya_low_power_sleep_window.h"
#include "tuya_low_power_standby_state.h"
#include "tuya_low_power_uart_errors.h"
#include "tuya_uart.h"
#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD
#include "tuya_low_power_autobaud.h"
#endif

namespace esphome::tuya {

// A low_power datapoint write while it waits in the queue; a version-3 MCU gets it as CMD06
constexpr auto LP_WRITE_CMD = static_cast<TuyaCommandType>(0x09);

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
  TuyaLowPowerWireTransactions lp_wire_{};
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

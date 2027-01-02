#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER

#include "tuya_low_power.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <utility>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#ifdef USE_NETWORK
#include "esphome/components/network/util.h"
#endif

namespace esphome::tuya {

ESPHOME_LOG_TAG(TAG, "tuya");
ESPHOME_LOG_TAG(LP_TAG, "tuya.low_power");
static constexpr uint32_t LP_V3_STATUS_POLL_MS = 60000;  // Firmware 1.0.9 reports device changes only when asked
static constexpr uint32_t LP_V3_STATUS_RETRY_MS = 3000;  // Repeats a lost status query until the first report
static constexpr uint32_t LP_V3_LATE_REPLY_MS = 10000;   // Later, a CMD07 is the MCU's own report, not a late answer
static constexpr uint32_t LP_COMMAND_DELAY_MS = 10;
static constexpr uint32_t LP_MCU_SILENT_MS = 200;  // The MCU sleeps soon after its last byte: woken before a command
static constexpr uint32_t LP_MCU_WAKE_REPORTS_MS = 1000;
static constexpr uint32_t LP_PRODUCT_RETRY_MS = 500;  // After a bad product info or a lost answer: 5, then every 30 s
static constexpr uint8_t LP_PRODUCT_RETRIES = 5;
static constexpr uint32_t LP_PRODUCT_SLOW_RETRY_MS = 30000;

static constexpr uint32_t LP_NETWORK_STATUS_INTERVAL_ID = 0;

static bool is_low_power_write(const TuyaCommand &command) { return command.cmd == LP_WRITE_CMD; }
static constexpr auto LP_NETWORK_CMD = static_cast<TuyaCommandType>(LP_CMD_NETWORK);  // Queued: not across a write

// A datapoint list the decoder takes whole; a boolean is 0 or 1.
static bool valid_datapoints(const uint8_t *data, size_t len) {
  size_t size = len < 4 ? 0 : 1;
  for (size_t offset = 0; size != 0 && offset < len; offset += size) {
    size = report_entry_size(data + offset, len - offset);
    if (size != 0 &&
        ((data[offset + 1] == static_cast<uint8_t>(TuyaDatapointType::BOOLEAN) && data[offset + 4] > 1) ||
         !TuyaLowPowerSleepWindow::valid_datapoint(data[offset], data[offset + 1], data + offset + 4, size - 4)))
      size = 0;
  }
  return size != 0;
}

void TuyaLowPowerUART::setup() {
  this->init_state_ = TuyaInitState::INIT_PRODUCT;
  this->setup_low_power_sleep_();
  this->lp_uart_rx_errors_.reset(this->low_power_uart_rx_error_count_());
  setup_output_pin(this->mcu_wake_pin_, false);  // Inactive logical level
  if (!this->start_low_power_autobaud_())
    this->send_low_power_product_query_(false);
  this->set_interval(LP_NETWORK_STATUS_INTERVAL_ID, 1000, [this] { this->send_low_power_network_(); });
}

bool TuyaLowPowerUART::check_low_power_uart_rx_errors_() {
  const uint32_t count = this->low_power_uart_rx_error_count_();
  if (!this->lp_uart_rx_errors_.observe(count, this->low_power_autobaud_searching_()))
    return false;
  // A report or ACK may have been lost: nothing known about the MCU is trusted until the product info and the
  // full status arrived again
  ESP_LOGW(LP_TAG, "MCU UART lost or damaged received bytes (%" PRIu32 " in all); resynchronizing", count);
  this->preempt_low_power_sleep_();
  this->reader_.reset();
  this->expected_response_.reset();
  this->lp_session_.command_timeout();
  this->lp_wire_.transport_fault();  // A write that may have reached the MCU is not sent again
  this->lp_network_status_ = 0xFF;
  this->begin_low_power_product_retry_(App.get_loop_component_start_time());
  // As after an ACK timeout: unsent writes wait for the full resync, queued handshake commands are stale
  auto &queue = this->command_queue_;
  queue.erase(std::remove_if(queue.begin(), queue.end(), [](const TuyaCommand &c) { return !is_low_power_write(c); }),
              queue.end());
  return true;
}

void TuyaLowPowerUART::send_datapoint_write(uint8_t datapoint_id, TuyaDatapointType datapoint_type, const uint8_t *data,
                                            size_t len, bool forced) {
  if (this->check_low_power_write_(datapoint_id, datapoint_type, data, len))
    TuyaUARTTransport::send_datapoint_write(datapoint_id, datapoint_type, data, len, forced);
}

bool TuyaLowPowerUART::check_low_power_write_(uint8_t datapoint_id, TuyaDatapointType datapoint_type,
                                              const uint8_t *data, size_t len) {
  if (this->low_power_mcu_updating_()) {
    ESP_LOGW(LP_TAG, "Refusing a write of datapoint %u while the MCU firmware is updated", datapoint_id);
    return false;
  }
  if (!TuyaLowPowerSleepWindow::valid_datapoint(datapoint_id, static_cast<uint8_t>(datapoint_type), data, len)) {
    ESP_LOGE(LP_TAG, "Refusing a malformed write of datapoint %u", datapoint_id);
    return false;
  }
  if (this->lp_sleep_window_.written(datapoint_id))
    this->begin_low_power_product_retry_(App.get_loop_component_start_time());
  return true;
}

static constexpr uint8_t LP_V0_REFRESH_DATAPOINT = 106;  // A trigger: the MCU sends its state, not the datapoint

bool TuyaLowPowerUART::request_low_power_refresh() {
  if (!this->lp_session_.ready() || this->low_power_mcu_updating_())
    return false;
  if (this->lp_v3_) {
    this->send_empty_command_(static_cast<TuyaCommandType>(LP_CMD_V3_QUERY));
  } else {
    static constexpr uint8_t REFRESH = 1;
    this->send_datapoint_write(LP_V0_REFRESH_DATAPOINT, TuyaDatapointType::BOOLEAN, &REFRESH, 1, true);
  }
  return true;
}

void TuyaLowPowerUART::loop() {
  if (this->check_low_power_uart_rx_errors_())
    this->discard_available();  // Bytes after a lost or damaged one cannot form a trusted frame
  // A received byte ends a pending sleep grant; so does each frame, also one with a bad checksum (frame_received())
  if (this->available() != 0)
    this->on_low_power_rx_byte_();
  this->read_frames_();
  if (!this->parent_->is_connected()) {  // A network or USB UART; the product query recovers once it is back
    this->mcu_wake_pulse_running_();     // A running wake pulse still ends on time
    this->expected_response_.reset();
    this->stop_low_power_sleep_();
    this->lp_session_.command_timeout();
    this->lp_wire_.transport_fault();
    this->lp_network_status_ = 0xFF;
    this->status_set_warning(LOG_STR("MCU UART not connected"));
    this->begin_low_power_product_retry_(App.get_loop_component_start_time());
    return;
  }
  this->poll_low_power_product_probe_();
  if (!this->poll_low_power_autobaud_())
    return;
  this->poll_low_power_product_recovery_();
  // The state counts as known only once the command that asked for it (CMD02) has its ACK too
  const auto event = this->lp_wire_.active() || this->reader_.receiving()
                         ? TuyaLowPowerSession::Event::EVENT_NONE
                         : this->lp_session_.update(App.get_loop_component_start_time());
  switch (event) {
    case TuyaLowPowerSession::Event::EVENT_SYNCHRONIZED:
      this->lp_standby_.recovered();  // Every fault that starts a recovery also ends the synchronization
      this->status_clear_warning();
      this->finish_low_power_sync_();
      break;
    case TuyaLowPowerSession::Event::EVENT_TIMED_OUT:
      ESP_LOGW(LP_TAG, "Status or write report timeout; requesting the MCU state again");
      this->status_set_warning(LOG_STR("MCU status timeout"));
      this->lp_network_status_ = 0xFF;
      break;
    default:
      break;
  }
  if (this->lp_unreported_writes_.any() && this->lp_session_.synchronized() &&
      App.get_loop_component_start_time() - this->lp_write_sent_ms_ >= TuyaLowPowerSession::REPORT_TIMEOUT_MS) {
    // Not reported, also not in the status after a resync: their entities go back to the values the MCU reported
    const auto unreported = std::exchange(this->lp_unreported_writes_, {});
    for (size_t id = 0; id < unreported.size(); id++) {
      if (unreported.test(id))
        this->republish_datapoint_(id);
    }
  }
  this->process_command_queue();
  this->poll_low_power_mcu_update_();
  this->poll_low_power_v3_status_();
  this->poll_low_power_sleep_();
}

void TuyaLowPowerUART::poll_low_power_v3_status_() {
  const bool synced = this->lp_session_.synchronized();
  // Queued writes wait for the status this asks for, so only other queued commands hold it back. Not while the MCU
  // sleeps under its consent.
  if (!this->lp_v3_ || !this->lp_v3_mode_acked_ || (synced && this->lp_v3_pushes_) || this->lp_session_.busy() ||
      !this->lp_wire_.idle() || this->reader_.receiving() || this->lp_standby_.requested() ||
      !std::all_of(this->command_queue_.begin(), this->command_queue_.end(), is_low_power_write))
    return;
  const uint32_t now = App.get_loop_component_start_time();
  if (now - this->lp_v3_last_poll_ms_ < (synced ? LP_V3_STATUS_POLL_MS : LP_V3_STATUS_RETRY_MS))
    return;
  this->lp_v3_last_poll_ms_ = now;
  ESP_LOGV(LP_TAG, "Polling MCU status with CMD08");
  this->send_empty_command_(static_cast<TuyaCommandType>(LP_CMD_V3_QUERY));  // Queued, so a sleeping MCU is woken first
}

void TuyaLowPowerUART::handle_command(uint8_t command, uint8_t version, const uint8_t *buffer, size_t len) {
  this->lp_mcu_heard_ms_ = millis();  // Only a valid frame shows that the MCU is awake, not noise on its line
  if (!this->low_power_autobaud_frame_(command, buffer, len))
    return;
  // A malformed report confirms nothing and leaves an overdue write to its fallback status query
  if (command == LP_CMD_V3_REPORT && !valid_datapoints(buffer, len)) {
    ESP_LOGW(LP_TAG, "Rejecting malformed CMD07 report");
    return;
  }
  const uint32_t now = App.get_loop_component_start_time();
  // CMD07 confirms a version-3 write (CMD06), but not as the late answer to a poll given up on: older values
  const bool stale = command == LP_CMD_V3_REPORT && this->lp_v3_late_reply_ && this->lp_wire_.active() &&
                     this->lp_wire_.command() == LP_CMD_V3_WRITE &&
                     now - this->lp_v3_last_poll_ms_ < LP_V3_LATE_REPLY_MS;
  // A late answer to an expired command must not complete a newer one.
  if (!stale && this->lp_wire_.overdue(now) && this->lp_wire_.accepts(command, buffer, len, this->lp_v3_)) {
    if (!this->lp_wire_.abandon_report(now)) {  // A late CMD07 confirms nothing, but its values are still taken
      ESP_LOGW(LP_TAG, "Discarding overdue MCU ACK CMD 0x%02X; recovery required", command);
      return;
    }
    this->lp_v3_late_reply_ = true;
    this->expected_response_.reset();
  }
  const bool answered = !stale && this->lp_wire_.complete(command, buffer, len, this->lp_v3_);
  if (answered)
    this->expected_response_.reset();
  this->on_low_power_frame_(command, buffer, len);
  if (command == LP_CMD_NETWORK && !answered)  // An unasked CMD02 must not advance the version-3 handshake
    return;
  // The write is settled by the full status after its timeout; writes wait for it, and later frames may be old too
  if (stale)
    this->lp_session_.reset_status();
  this->handle_low_power_command_(command, version, buffer, len);
  this->lp_v3_late_reply_ |= stale;
  // During a recovery a frame shows that the MCU is awake: ask for the product info now, not at the next retry.
  if (command != LP_CMD_PRODUCT && this->lp_product_retry_active_ && !this->lp_wire_.active() &&
      !this->lp_session_.busy() && this->lp_probe_pending_ == ProductProbe::PRODUCT_PROBE_NONE &&
      static_cast<int32_t>(now - this->lp_product_probe_ms_) >= static_cast<int32_t>(LP_PRODUCT_RETRY_MS)) {
    this->lp_product_probe_ms_ = now;
    this->lp_product_retry_at_ = now + LP_PRODUCT_RETRY_MS;
    this->send_product_query_now_(true);
  }
}

void TuyaLowPowerUART::send_low_power_raw_command_(const TuyaCommand &command) {
  this->last_command_timestamp_ = millis();
  const auto cmd = static_cast<uint8_t>(command.cmd);
  const uint32_t now = App.get_loop_component_start_time();
  if (TuyaLowPowerWireTransaction::waits(cmd)) {
    if (!this->lp_wire_.begin(cmd, now, command.payload.empty() ? 0 : command.payload[0])) {
      ESP_LOGE(LP_TAG, "Refusing an overlapping MCU transaction");
      this->lp_session_.command_timeout();
      this->lp_wire_.transport_fault();
      this->begin_low_power_product_retry_(now);
      return;
    }
    this->expected_response_ = command.cmd;
  }
  // CMD02 0x04 asks a version-0 MCU for its full status, CMD08 a version-3 MCU; writes wait until it is over
  if ((cmd == LP_CMD_NETWORK && command.payload.size() == 1 && command.payload[0] == 0x04 && !this->lp_v3_) ||
      cmd == LP_CMD_V3_QUERY)
    this->lp_session_.begin_full_status(now, cmd == LP_CMD_V3_QUERY);
  if ((cmd == LP_CMD_V3_WRITE || cmd == LP_CMD_V3_QUERY) && this->lp_v3_)
    this->lp_v3_last_query_ms_ = now;  // The CMD07 it causes is a reply, not a report of its own.
  if (cmd == LP_CMD_WRITE)
    this->lp_session_.begin_write(now);
  ESP_LOGV(LP_TAG, "Sending MCU CMD=0x%02X len=%u", cmd, static_cast<unsigned>(command.payload.size()));
  this->send_low_power_direct_(cmd, command.payload.data(), command.payload.size());
}

void TuyaLowPowerUART::begin_mcu_wake_pulse_() {
  if (this->mcu_wake_pin_ == nullptr || this->lp_mcu_wake_pulse_active_)
    return;
  this->mcu_wake_pin_->digital_write(true);
  // millis(), not the loop time: the pulse may start late in a loop pass and must last its full length.
  this->lp_mcu_wake_pulse_until_ = millis() + this->lp_product_.mcu_wake_pulse_ms;
  this->lp_mcu_wake_pulse_active_ = true;
  // The CMD07 that answers the pulse is not a report the MCU sent on its own
  this->lp_v3_last_query_ms_ = App.get_loop_component_start_time();
  this->lp_high_freq_.start();
}

// Ends a finished wake pulse. True while the pulse still runs: nothing may go to the MCU before it has woken.
bool TuyaLowPowerUART::mcu_wake_pulse_running_() {
  if (!this->lp_mcu_wake_pulse_active_)
    return false;
  if (static_cast<int32_t>(millis() - this->lp_mcu_wake_pulse_until_) < 0)
    return true;
  this->mcu_wake_pin_->digital_write(false);
  this->lp_mcu_wake_pulse_active_ = false;
  this->lp_high_freq_.stop();
  this->lp_mcu_woken_ms_ = millis();  // From the end of the pulse, so the command beats the MCU's next sleep
  this->lp_mcu_wake_fresh_ = true;
  if (this->lp_awake_notification_pending_) {
    this->lp_awake_notification_pending_ = false;
    this->send_low_power_awake_frame_();
  }
  return false;
}

void TuyaLowPowerUART::send_low_power_product_query_(bool direct_probe) {  // direct_probe: CMD01 outside the queue
  if (this->mcu_wake_pin_ == nullptr) {
    this->send_product_query_now_(direct_probe);
    return;
  }
  // Like the original module firmware, wake the MCU before CMD01; it goes out when the pulse is over.
  this->lp_probe_pending_ = direct_probe ? ProductProbe::PRODUCT_PROBE_DIRECT : ProductProbe::PRODUCT_PROBE_QUEUED;
  this->begin_mcu_wake_pulse_();
}

void TuyaLowPowerUART::poll_low_power_product_probe_() {
  if (this->lp_probe_pending_ == ProductProbe::PRODUCT_PROBE_NONE || this->mcu_wake_pulse_running_())
    return;
  const bool direct_probe = this->lp_probe_pending_ == ProductProbe::PRODUCT_PROBE_DIRECT;
  this->lp_probe_pending_ = ProductProbe::PRODUCT_PROBE_NONE;
  this->send_product_query_now_(direct_probe);
}

void TuyaLowPowerUART::send_product_query_now_(bool direct_probe) {
  if (direct_probe) {
    this->send_low_power_direct_(LP_CMD_PRODUCT, {});
    this->low_power_autobaud_probe_sent_();  // The scan sends only direct probes
  } else {
    this->send_empty_command_(TuyaCommandType::PRODUCT_QUERY);
  }
}

void TuyaLowPowerUART::begin_low_power_product_retry_(uint32_t now) {
  if (this->lp_product_retry_active_)
    return;
  this->lp_product_retry_active_ = true;
  this->lp_product_retries_ = LP_PRODUCT_RETRIES + 1;  // The last one starts the slow retries
  this->lp_product_retry_at_ = now + LP_PRODUCT_RETRY_MS;
}

void TuyaLowPowerUART::poll_low_power_product_recovery_() {
  if (!this->lp_product_retry_active_)
    return;
  const uint32_t now = App.get_loop_component_start_time();
  // Not during a report series or a write; the quarantined queue does not hold the retry back.
  const bool idle = !this->lp_session_.busy() && !this->lp_wire_.active() && !this->expected_response_.has_value() &&
                    !this->reader_.receiving();
  if (static_cast<int32_t>(now - this->lp_product_retry_at_) < 0 || !idle)
    return;
  if (this->lp_product_retries_ > 1) {
    --this->lp_product_retries_;
    this->lp_product_retry_at_ = now + LP_PRODUCT_RETRY_MS;
  } else {
    // The MCU may sleep without a wake line, or be gone: keep asking, more slowly, and keep listening.
    if (std::exchange(this->lp_product_retries_, 0) != 0) {
      ESP_LOGW(LP_TAG, "MCU does not answer CMD01; asking every %" PRIu32 " s", LP_PRODUCT_SLOW_RETRY_MS / 1000);
    }
    this->status_set_warning(LOG_STR("MCU does not answer"));
    this->lp_product_retry_at_ = now + LP_PRODUCT_SLOW_RETRY_MS;
  }
  this->lp_product_probe_ms_ = now;
  this->send_low_power_product_query_(true);
}

void TuyaLowPowerUART::process_command_queue() {
  const uint32_t now = App.get_loop_component_start_time();
  // A write queued outside the loop blocks sleep at once
  this->update_low_power_sleep_lock_();
  if (this->mcu_wake_pulse_running_())
    return;
  // After the pulse check, which may stamp its end; the command timestamp of send_frame_() comes from millis() too.
  const uint32_t wire_now = millis();
  // A version-0 MCU reports some time after its ACK, so ACK and report have separate timeouts.
  const bool product_query = this->lp_wire_.active() && this->lp_wire_.command() == LP_CMD_PRODUCT;
  const bool unreported_write = this->lp_wire_.active() && this->lp_wire_.command() == LP_CMD_V3_WRITE;
  if (this->lp_wire_.abandon_report(now)) {
    // No quarantine: MCU firmware 1.0.9 applies some writes without a CMD07 report. Ask for the state instead.
    this->lp_v3_late_reply_ = true;
    this->expected_response_.reset();
    // After an MCU restart the working-mode handshake asks for the status itself, and must go out first
    if (unreported_write && this->lp_v3_mode_acked_) {
      this->lp_session_.reset_status();  // The full status that follows decides; until then writes wait
      this->command_queue_.insert(this->command_queue_.begin(), TuyaCommand{.cmd = TuyaCommandType(LP_CMD_V3_QUERY)});
    }
  } else if (this->lp_wire_.expire(now)) {
    this->expected_response_.reset();
    this->lp_session_.command_timeout();
    this->lp_network_status_ = 0xFF;
    // Recover with the direct CMD01 probe; a queued one would wait behind the quarantined queue.
    this->begin_low_power_product_retry_(now);
    ESP_LOGW(LP_TAG, "MCU command ACK timeout (product=%s); writes wait for a full resync", YESNO(product_query));
    this->status_set_warning(LOG_STR("MCU command ACK timeout"));
    // Unsent writes wait for the full resync, which no late ACK can reach; queued handshake commands are stale.
    auto &queue = this->command_queue_;
    queue.erase(std::remove_if(queue.begin(), queue.end(), [](const TuyaCommand &c) { return !is_low_power_write(c); }),
                queue.end());
  }
  // A running MCU update owns the line
  if (this->lp_session_.busy() || this->lp_wire_.active() || this->lp_wire_.faulted() ||
      this->low_power_mcu_updating_() || this->expected_response_.has_value() || this->reader_.receiving() ||
      this->handling_frame_ || static_cast<uint32_t>(wire_now - this->last_command_timestamp_) <= LP_COMMAND_DELAY_MS)
    return;
  // Before the product info only CMD01 may go out; writes wait until the MCU's state is known.
  auto next = std::find_if(this->command_queue_.begin(), this->command_queue_.end(), [&](const TuyaCommand &c) {
    if (!this->lp_session_.has_product())
      return c.cmd == TuyaCommandType::PRODUCT_QUERY;
    // With a wake line, writes wait for the end of reports the MCU started on its own, not of a wake pulse's reports
    return !is_low_power_write(c) ||
           (this->lp_session_.ready() && (this->mcu_wake_pin_ == nullptr || this->lp_session_.quiet(now) ||
                                          wire_now - this->lp_mcu_woken_ms_ < LP_MCU_WAKE_REPORTS_MS));
  });
  if (next == this->command_queue_.end())
    return;
  // The MCU may sleep under its consent: the consent ends first, and the command follows the wake notice
  if (this->lp_standby_.requested() || this->lp_cmd38_pending_) {
    this->preempt_low_power_sleep_();
    return;
  }
  // A silent MCU may sleep and listens only after a wake pulse; the command goes out once the pulse is over. A
  // version-0 MCU can fall asleep right after its own answer, so for it only a fresh, unanswered pulse counts.
  const bool woken = wire_now - this->lp_mcu_woken_ms_ <= LP_MCU_SILENT_MS;
  const bool awake =
      this->lp_v3_ ? woken || wire_now - this->lp_mcu_heard_ms_ <= LP_MCU_SILENT_MS : woken && this->lp_mcu_wake_fresh_;
  if (this->mcu_wake_pin_ != nullptr && !awake) {
    this->begin_mcu_wake_pulse_();
    return;
  }
  TuyaCommand command = std::move(*next);
  this->command_queue_.erase(next);
  if (is_low_power_write(command)) {
    if (command.payload[0] != LP_V0_REFRESH_DATAPOINT)  // Never reported, so nothing to restore
      this->lp_unreported_writes_.set(command.payload[0]);
    this->lp_write_sent_ms_ = now;
    if (this->lp_v3_)
      command.cmd = static_cast<TuyaCommandType>(LP_CMD_V3_WRITE);
  }
  this->send_low_power_raw_command_(command);
}

// Sends one frame right away, outside the queue: ACKs and time replies must not wait behind a write.
void TuyaLowPowerUART::send_low_power_direct_(uint8_t command, const uint8_t *data, size_t len, const uint8_t *tail,
                                              size_t tail_len) {
  const size_t total = len + tail_len;
  if (total > 65535)
    return;
  this->reader_.drop_kept();  // A partial frame kept by an idle flush must not merge into the reply
  this->lp_idle_since_ms_ = App.get_loop_component_start_time();
  const uint8_t header[] = {0x55, 0xAA, 0x00, command, static_cast<uint8_t>(total >> 8), static_cast<uint8_t>(total)};
  const uint8_t checksum = sum_bytes(header, sizeof(header)) + sum_bytes(data, len) + sum_bytes(tail, tail_len);
  // Like send_frame_(): a UART debug action run inside the write only queues
  this->last_command_timestamp_ = millis();
  const bool handling_frame = this->handling_frame_;
  this->handling_frame_ = true;
  this->write_array(header, sizeof(header));
  if (len != 0)
    this->write_array(data, len);
  if (tail_len != 0)
    this->write_array(tail, tail_len);
  this->write_byte(checksum);
  this->handling_frame_ = handling_frame;
}

void TuyaLowPowerUART::send_low_power_network_() {
  // Not during a write or status series, nor in quarantine: the 1 s interval and the next product info resend it
  if (!this->lp_session_.has_product() || this->lp_session_.busy() || this->lp_wire_.faulted() ||
      this->low_power_network_held_() || this->low_power_mcu_updating_())
    return;
  // The MCU reports only to a module "connected to the cloud" (0x04); a build without network always is one.
  uint8_t status = 0x04;
#ifdef USE_NETWORK
  if (!network::is_connected())
    status = 0x02;
#endif
  if (status == this->lp_network_status_)
    return;
  this->lp_network_status_ = status;
  // Version 3 after the working-mode query (CMD02) gets the state as CMD03, queued so a sleeping MCU is woken
  const bool v3_state = this->lp_v3_ && this->lp_v3_mode_acked_;
  const auto cmd = v3_state ? static_cast<TuyaCommandType>(0x03) : LP_NETWORK_CMD;
  if (!v3_state) {
    this->lp_session_.reset_status();
    if (status == 0x04)
      this->lp_wake_guard_ms_ = App.get_loop_component_start_time();
  }
  // A queued one is updated in place, keeping the order on the wire (version 3: CMD02 is the empty mode query)
  for (auto &queued : this->command_queue_) {
    if (queued.cmd == cmd) {
      if (!queued.payload.empty())
        queued.payload[0] = status;
      return;
    }
  }
  if (this->lp_v3_ && !v3_state) {
    this->send_empty_command_(LP_NETWORK_CMD);
  } else {
    this->send_command_({.cmd = cmd, .payload = {status}});
  }
}

void TuyaLowPowerUART::send_low_power_time_(uint8_t command) {
  std::array<uint8_t, 8> payload{};  // Local calendar time (version 0: CMD06, version 3: CMD1C).
#ifdef USE_TIME
  if (this->time_id_ != nullptr) {
    const auto now = this->time_id_->now();
    if (now.is_valid() && now.year >= 2000 && now.year <= 2255) {
      const uint8_t weekday = static_cast<uint8_t>(now.day_of_week == 1 ? 7 : now.day_of_week - 1);
      payload = {1,
                 static_cast<uint8_t>(now.year - 2000),
                 static_cast<uint8_t>(now.month),
                 static_cast<uint8_t>(now.day_of_month),
                 static_cast<uint8_t>(now.hour),
                 static_cast<uint8_t>(now.minute),
                 static_cast<uint8_t>(now.second),
                 weekday};
    }
  }
#endif
  if (payload[0] == 0) {
    ESP_LOGW(LP_TAG, "MCU asked for the time before it was known");
  } else {
    ESP_LOGD(LP_TAG, "Sending local time to the MCU (CMD%02X)", command);
  }
  this->send_low_power_direct_(command, payload.data(), payload.size());
}

void TuyaLowPowerUART::dump_config() {
  this->dump_mcu_config_();
  Tuya::dump_config();
}

void TuyaLowPowerUART::dump_mcu_config_() {  // Also logged again once the MCU's state is known
  ESP_LOGCONFIG(TAG, "Tuya:\n"
                     "  Protocol: low_power");
  LOG_PIN("  MCU Wake Pin: ", this->mcu_wake_pin_);
  this->dump_low_power_autobaud_();
  if (this->init_state_ != TuyaInitState::INIT_DONE) {
    ESP_LOGCONFIG(TAG, "  Configuration will be reported when the MCU's state is known");
    return;
  }
  this->dump_datapoints_();
  ESP_LOGCONFIG(TAG, "  Product: '%s'", this->product_ ? this->product_.get() : LOG_STR_LITERAL(""));
}

bool TuyaLowPowerUART::accepts_frame_version(uint8_t version) const {
  if (version == 0 || version == 3)
    return true;
  ESP_LOGW(TAG, "Invalid low-power MCU frame version: %u", version);
  return false;
}

void TuyaLowPowerUART::datapoint_reported(uint8_t datapoint_id) {
  // Here, not for the whole report: a listener of an earlier datapoint still sees this write as waiting
  this->lp_unreported_writes_.reset(datapoint_id);
}

bool TuyaLowPowerUART::datapoint_write_waits(uint8_t datapoint_id) const {
  // A sent write waits for its report (or the timeout); before the MCU's state is known no stored value is current
  return !this->lp_session_.synchronized() || this->lp_unreported_writes_.test(datapoint_id) ||
         TuyaUARTTransport::datapoint_write_waits(datapoint_id);
}

void TuyaLowPowerUART::finish_low_power_sync_() {
  if (this->init_state_ == TuyaInitState::INIT_DONE)
    return;
  this->init_state_ = TuyaInitState::INIT_DONE;
  if (!std::exchange(this->lp_children_set_up_, true))
    this->mark_initialized_();  // At boot only now, when the reports have told the children their datapoint types
  if (!std::exchange(this->lp_mcu_ready_, true))
    this->mcu_ready_callback_.call();  // Once per boot
  ESP_LOGI(LP_TAG, "MCU status synchronized");
  this->dump_mcu_config_();
}

void TuyaLowPowerUART::handle_low_power_command_(uint8_t command, uint8_t version, const uint8_t *data, size_t len) {
  if (this->low_power_mcu_updating_() && this->handle_low_power_mcu_update_(command, data, len))
    return;
  switch (command) {
    case 0x00:  // Heartbeat; 00 only right after the MCU started.
      if (len != 1 || data[0] != 0)
        return;
      if (!this->lp_session_.has_product()) {
        // During a recovery the frame handler sends CMD01 directly; a queued one would resync a second time.
        if (!this->lp_product_retry_active_)
          this->send_empty_command_(TuyaCommandType::PRODUCT_QUERY);
      } else {
        this->lp_session_.reset_status();
        this->lp_network_status_ = 0xFF;
        this->lp_v3_mode_acked_ = false;  // A restarted version-3 MCU needs the working-mode handshake again
        // Its sleep mode may have changed, as an HC32 computes it from its sleep window
        this->lp_sleep_window_.mcu_restarted();
        this->begin_low_power_product_retry_(App.get_loop_component_start_time());
        this->init_state_ = TuyaInitState::INIT_DATAPOINT;  // Its children are set up again before its first report
        this->lp_children_set_up_ = false;
        this->send_low_power_network_();
        // A quarantined queue does not drain, so repeated restarts must not pile up CMD13
        if (std::none_of(this->command_queue_.begin(), this->command_queue_.end(),
                         [](const TuyaCommand &c) { return c.cmd == static_cast<TuyaCommandType>(0x13); }))
          this->send_empty_command_(static_cast<TuyaCommandType>(0x13));
      }
      return;
    case LP_CMD_PRODUCT: {
      TuyaLowPowerProductInfo incoming{};
      ESP_LOGD(LP_TAG, "MCU product info: %.*s", static_cast<int>(len > 200 ? 200 : len),
               reinterpret_cast<const char *>(data));
      if (!incoming.parse(data, len)) {
        // Like the original module firmware, ask again after 500 ms, a bounded number of times.
        this->lp_session_.command_timeout();
        this->begin_low_power_product_retry_(App.get_loop_component_start_time());
        ESP_LOGW(LP_TAG, "Malformed product info; asking again");
        return;
      }
      if (!this->product_)  // For dump_config; kept for the next product info, so a recovery does not allocate
        this->product_ = std::make_unique<char[]>(MAX_FRAME_SIZE + 1);
      static_cast<char *>(std::memcpy(this->product_.get(), data, len))[len] = '\0';
      const bool had_product = this->lp_session_.has_product();
      this->lp_product_ = incoming;
      this->lp_v3_mode_acked_ = false;
      this->lp_v3_pushes_ = false;
      if (this->lp_v3_ != (version == 3)) {
        this->lp_v3_ = version == 3;
        ESP_LOGI(LP_TAG, "MCU frames with protocol version %u: status %s, writes %s", version,
                 this->lp_v3_ ? LOG_STR_LITERAL("CMD08/CMD07") : LOG_STR_LITERAL("CMD05"),
                 this->lp_v3_ ? LOG_STR_LITERAL("CMD06") : LOG_STR_LITERAL("CMD09"));
      }
      this->lp_product_retry_active_ = false;
      if (had_product) {
        this->lp_session_.reset_status();  // A repeated product info does not prove the known state current
        this->lp_network_status_ = 0xFF;
      }
      this->lp_session_.product_received();
      this->lp_sleep_window_.product_received();
      if (this->lp_wire_.faulted())  // Ends the quarantine after an ACK timeout; the full status is still needed
        this->lp_wire_.recovered();
      if (this->init_state_ != TuyaInitState::INIT_DONE)
        this->init_state_ = TuyaInitState::INIT_DATAPOINT;
      ESP_LOGI(LP_TAG, "MCU PID %s version %s", incoming.pid.data(), incoming.version.data());
      this->configure_low_power_wake_lines_();
      this->send_low_power_network_();
      return;
    }
    case LP_CMD_NETWORK:  // The network state ACK, or for version 3 the working-mode answer
      if (this->lp_v3_) {
        // Like the original module firmware, report the network state (CMD03) and ask for the status (CMD08).
        this->lp_v3_mode_acked_ = true;
        if (this->lp_network_status_ != 0xFF)
          this->send_low_power_direct_(0x03, {this->lp_network_status_});
        ESP_LOGD(LP_TAG, "Querying MCU status with CMD08");
        this->lp_v3_last_poll_ms_ = this->lp_v3_last_query_ms_ = App.get_loop_component_start_time();
        this->lp_session_.begin_full_status(this->lp_v3_last_poll_ms_);
        this->send_low_power_direct_(LP_CMD_V3_QUERY, {});
      }
      return;
    case 0x03:  // Network state ACK of a version-3 MCU
      return;
    case 0x25:  // The original module firmware acknowledges this notice with an empty CMD25.
      if (this->lp_v3_ && len == 0)
        this->send_low_power_direct_(0x25, {});
      return;
    case LP_CMD_V3_REPORT: {
      if (!this->lp_v3_)
        return;
      const uint32_t now = App.get_loop_component_start_time();
      // The late answer to a CMD06/CMD08 given up on; the flag ends with the next CMD07 unless it was stale
      const bool late =
          std::exchange(this->lp_v3_late_reply_, false) && now - this->lp_v3_last_query_ms_ < LP_V3_LATE_REPLY_MS;
      // Later frames may still carry old values, so with no command waiting writes wait until the late status is quiet
      if (late && this->lp_wire_.idle() && this->lp_session_.synchronized())
        this->lp_session_.begin_full_status(now, true);
      this->lp_session_.observe_report(now);
      if (late) {
        this->lp_v3_last_query_ms_ = now;
      } else if (!this->lp_v3_pushes_ && this->lp_session_.synchronized() && !this->lp_session_.busy() &&
                 now - this->lp_v3_last_query_ms_ > 3000) {  // A long status series is still a reply
        this->lp_v3_pushes_ = true;
        ESP_LOGI(LP_TAG, "MCU reports changes on its own; status polling stopped");
      }
      // The full status after CMD08 comes as several frames (firmware 1.0.9: three): the session ends it when quiet
      this->parse_low_power_datapoints_(data, len);
      return;
    }
    case 0x05: {  // Datapoint reports of a version-0 MCU; each datapoint is acknowledged on its own.
      if (len == 2 && data[0] == 0)
        return;  // An ACK, not a report
      // Check the whole list first; a malformed frame gets no ACK at all.
      if (!valid_datapoints(data, len)) {
        ESP_LOGW(LP_TAG, "Rejecting malformed CMD05 report");
        return;
      }
      bool stale = false;
      for (size_t offset = 0; offset < len; offset += 4 + encode_uint16(data[offset + 2], data[offset + 3])) {
        this->send_low_power_direct_(0x05, {0x00, data[offset]});
        stale |= this->lp_sleep_window_.reported(data[offset], data + offset + 4);
      }
      if (stale)
        this->begin_low_power_product_retry_(App.get_loop_component_start_time());
      this->lp_session_.observe_report(App.get_loop_component_start_time());
      this->parse_low_power_datapoints_(data, len);
      return;
    }
    case 0x06:  // Local time query (version 3: CMD1C)
    case 0x1C:
      if (len == 0 && (command == 0x06 || this->lp_v3_))
        this->send_low_power_time_(command);
      return;
    case LP_CMD_WRITE:  // The ACK; only the report after it confirms the new value
      if (len == 0)
        this->lp_session_.write_ack(App.get_loop_component_start_time());
      return;
    case LP_V0_SLEEP_CMD:  // A version-0 MCU asks whether the module can sleep
      this->handle_low_power_sleep_request_(data, len);
      return;
    case LP_V3_SLEEP_CMD:  // The sleep handshake of a version-3 MCU
      this->handle_low_power_v3_sleep_(data, len);
      return;
    default:
      ESP_LOGD(LP_TAG, "Unhandled MCU CMD 0x%02X v%u len %u", command, version, static_cast<unsigned>(len));
      return;
  }
}

}  // namespace esphome::tuya

#endif  // USE_TUYA_LOW_POWER

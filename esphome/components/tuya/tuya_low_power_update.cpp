#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER

#include "tuya_low_power_uart.h"

#include "esphome/core/application.h"
#include "esphome/core/log.h"

// MCU firmware update over the Tuya MCU update commands: start with the image size, packets of offset and data, each
// acknowledged by an empty frame, then an empty packet at offset = size. The MCU checks the image's sum and installs
// it only when it matches, then restarts without an answer.
namespace esphome::tuya {

ESPHOME_LOG_TAG(LP_TAG, "tuya.low_power");
static constexpr uint8_t LP_UPDATE_ERASE_CMD = 0x0C;  // Version 0 only; no answer
static constexpr uint32_t LP_UPDATE_ERASE_MS = 1000;
static constexpr uint32_t LP_UPDATE_START_TIMEOUT_MS = 3000;
static constexpr uint32_t LP_UPDATE_PACKET_TIMEOUT_MS = 2000;
static constexpr uint8_t LP_UPDATE_PACKET_RETRIES = 3;
static constexpr uint32_t LP_UPDATE_INSTALL_MS = 10000;

bool TuyaLowPowerUART::low_power_update_mcu(const uint8_t *image, size_t size) {
  if (!this->lp_session_.has_product() || image == nullptr || size == 0 || size > UINT32_MAX) {
    ESP_LOGW(LP_TAG, "MCU update: MCU not identified yet or no image");
    return false;
  }
  if (this->lp_update_ != McuUpdate::MCU_UPDATE_IDLE) {
    ESP_LOGW(LP_TAG, "MCU update: already running");
    return false;
  }
  this->lp_update_image_ = image;
  this->lp_update_size_ = size;
  this->lp_update_offset_ = 0;
  this->lp_update_retries_ = 0;
  this->lp_update_percent_ = 0;
  this->lp_update_sent_ms_ = App.get_loop_component_start_time();
  this->lp_update_ = McuUpdate::MCU_UPDATE_START_PENDING;
  // A sleeping MCU is woken first; queued commands wait until the update ends
  this->preempt_low_power_sleep_();
  this->begin_mcu_wake_pulse_();
  this->update_low_power_sleep_lock_();
  ESP_LOGI(LP_TAG, "MCU update: starting, %u bytes", static_cast<unsigned>(size));
  return true;
}

void TuyaLowPowerUART::fail_low_power_mcu_update_(const LogString *reason) {
  // The MCU installs nothing without a complete image with a valid sum; it keeps running its firmware
  ESP_LOGE(LP_TAG, "MCU update failed at %u of %u bytes: %s; the MCU keeps its firmware",
           static_cast<unsigned>(this->lp_update_offset_), static_cast<unsigned>(this->lp_update_size_),
           LOG_STR_ARG(reason));
  this->lp_update_ = McuUpdate::MCU_UPDATE_IDLE;
  this->update_low_power_sleep_lock_();
}

void TuyaLowPowerUART::send_low_power_update_packet_() {
  const uint32_t offset = this->lp_update_offset_;
  const uint32_t rest = this->lp_update_size_ - offset;
  this->lp_update_chunk_ = rest < this->lp_update_packet_ ? rest : this->lp_update_packet_;
  uint8_t header[4];
  put_be32(header, offset);
  this->send_low_power_direct_(this->lp_v3_ ? 0x0B : 0x0E, header, sizeof(header), this->lp_update_image_ + offset,
                               this->lp_update_chunk_);
  this->lp_update_sent_ms_ = App.get_loop_component_start_time();
  this->lp_update_ = this->lp_update_chunk_ == 0 ? McuUpdate::MCU_UPDATE_FINAL_SENT : McuUpdate::MCU_UPDATE_PACKET_SENT;
}

void TuyaLowPowerUART::poll_low_power_mcu_update_() {
  const uint32_t now = App.get_loop_component_start_time();
  const uint32_t elapsed = now - this->lp_update_sent_ms_;
  switch (this->lp_update_) {
    case McuUpdate::MCU_UPDATE_START_PENDING: {
      if (this->lp_mcu_wake_pulse_active_ || this->lp_awake_notification_pending_ || this->lp_wire_.active() ||
          this->expected_response_.has_value() || this->reader_.receiving()) {
        if (elapsed > LP_UPDATE_START_TIMEOUT_MS)
          this->fail_low_power_mcu_update_(LOG_STR("the MCU link stayed busy"));
        return;
      }
      uint8_t size[4];
      put_be32(size, this->lp_update_size_);
      this->send_low_power_direct_(this->lp_v3_ ? 0x0A : 0x0D, size, sizeof(size));
      this->lp_update_sent_ms_ = now;
      this->lp_update_ = McuUpdate::MCU_UPDATE_START_SENT;
      return;
    }
    case McuUpdate::MCU_UPDATE_START_SENT:
      if (elapsed > LP_UPDATE_START_TIMEOUT_MS)
        this->fail_low_power_mcu_update_(LOG_STR("no answer to the start"));
      return;
    case McuUpdate::MCU_UPDATE_ERASE_WAIT:
      // The erase blocks the MCU for its whole length and has no answer
      if (elapsed < LP_UPDATE_ERASE_MS)
        return;
      this->lp_update_ = McuUpdate::MCU_UPDATE_SEND_PACKET;
      [[fallthrough]];
    case McuUpdate::MCU_UPDATE_SEND_PACKET:
      if (!this->lp_mcu_wake_pulse_active_)
        this->send_low_power_update_packet_();
      return;
    case McuUpdate::MCU_UPDATE_PACKET_SENT:
      if (elapsed < LP_UPDATE_PACKET_TIMEOUT_MS)
        return;
      if (++this->lp_update_retries_ > LP_UPDATE_PACKET_RETRIES) {
        this->fail_low_power_mcu_update_(LOG_STR("packet not acknowledged"));
        return;
      }
      ESP_LOGW(LP_TAG, "MCU update: no acknowledgement at %u, sending again",
               static_cast<unsigned>(this->lp_update_offset_));
      this->begin_mcu_wake_pulse_();  // The MCU may have fallen asleep
      this->lp_update_ = McuUpdate::MCU_UPDATE_SEND_PACKET;
      return;
    case McuUpdate::MCU_UPDATE_FINAL_SENT:
      if (elapsed < LP_UPDATE_INSTALL_MS)
        return;
      ESP_LOGI(LP_TAG, "MCU update: transfer complete, the MCU installs the image and restarts; restarting the module");
      this->lp_update_ = McuUpdate::MCU_UPDATE_IDLE;
      App.safe_reboot();
      return;
    case McuUpdate::MCU_UPDATE_IDLE:
      return;
  }
}

bool TuyaLowPowerUART::handle_low_power_mcu_update_(uint8_t command, const uint8_t *data, size_t len) {
  if (this->lp_update_ == McuUpdate::MCU_UPDATE_START_SENT && command == (this->lp_v3_ ? 0x0A : 0x0D)) {
    // Packet size: 0 = 256, 1 = 512, 2 = 1024 bytes
    const uint8_t code = len >= 1 && data[0] <= 2 ? data[0] : 0;
    this->lp_update_packet_ = 256u << code;
    ESP_LOGI(LP_TAG, "MCU update: MCU ready, packets of %u bytes", this->lp_update_packet_);
    if (this->lp_v3_) {
      // The version-3 start already erased the staging area
      this->lp_update_ = McuUpdate::MCU_UPDATE_SEND_PACKET;
    } else {
      // Flash only clears bits, so old data in the staging area would break the sum
      ESP_LOGI(LP_TAG, "MCU update: erasing the MCU staging area");
      this->send_low_power_direct_(LP_UPDATE_ERASE_CMD, {0x00});
      this->lp_update_sent_ms_ = App.get_loop_component_start_time();
      this->lp_update_ = McuUpdate::MCU_UPDATE_ERASE_WAIT;
    }
    return true;
  }
  if (command != (this->lp_v3_ ? 0x0B : 0x0E) || len != 0)
    return false;
  if (this->lp_update_ == McuUpdate::MCU_UPDATE_PACKET_SENT) {
    this->lp_update_offset_ += this->lp_update_chunk_;
    this->lp_update_retries_ = 0;
    const auto percent = static_cast<uint8_t>(100ull * this->lp_update_offset_ / this->lp_update_size_);
    if (percent / 10 != this->lp_update_percent_ / 10)
      ESP_LOGI(LP_TAG, "MCU update: %u%%", percent);
    this->lp_update_percent_ = percent;
    // After the last packet an empty one at offset = size ends the transfer
    this->lp_update_ = McuUpdate::MCU_UPDATE_SEND_PACKET;
    return true;
  }
  if (this->lp_update_ == McuUpdate::MCU_UPDATE_FINAL_SENT) {
    // An answer to the end packet means the MCU's sum check failed
    this->fail_low_power_mcu_update_(LOG_STR("the MCU rejected the image sum"));
    return true;
  }
  return false;
}

}  // namespace esphome::tuya

#endif  // USE_TUYA_LOW_POWER

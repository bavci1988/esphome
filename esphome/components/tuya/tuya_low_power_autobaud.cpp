#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD

#include "tuya_uart.h"

#include <cinttypes>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

namespace esphome::tuya {

ESPHOME_LOG_TAG(TAG, "tuya");  // dump_config, like the lines around it
ESPHOME_LOG_TAG(LP_TAG, "tuya.low_power");
// A warning is logged after this many probes without the product info
static constexpr uint32_t LP_AUTOBAUD_WARN_PROBES = 8;

bool TuyaUART::start_low_power_autobaud_() {
  if (!this->auto_baud_)
    return false;
  // The scan starts at the configured rate when it is one of the two
  this->lp_autobaud_.start(this->parent_->get_baud_rate());
  return true;
}

bool TuyaUART::poll_low_power_autobaud_() {
  if (!this->auto_baud_ || this->lp_autobaud_.locked())
    return true;
  const uint32_t now = App.get_loop_component_start_time();
  if (!this->lp_autobaud_.probe_due(now))
    return false;
  const uint32_t baud = this->lp_autobaud_.baud();
  // A repeated probe at the same rate does not restart the UART
  if (this->parent_->get_baud_rate() != baud) {
    this->parent_->set_baud_rate(baud);
#if defined(USE_ESP8266) || defined(USE_ESP32)
    // Validation allows auto_baud only on these platforms, where load_settings() exists
    this->parent_->load_settings(false);
#endif
    this->reader_.reset();  // A partial frame read at the old rate
  }
  this->lp_autobaud_.probe_sent(now);
  this->send_low_power_product_query_(true);
  const uint32_t attempts = this->lp_autobaud_.attempts();
  if (attempts % LP_AUTOBAUD_WARN_PROBES == 0) {
    ESP_LOGW(LP_TAG, "No product info at 9600 or 115200 baud after %" PRIu32 " probes", attempts);
    this->status_set_warning(LOG_STR("MCU baud rate not found"));
  } else {
    ESP_LOGD(LP_TAG, "Product query at %" PRIu32 " baud", baud);
  }
  return false;
}

bool TuyaUART::low_power_autobaud_frame_(uint8_t command, const uint8_t *buffer, size_t len) {
  if (!this->auto_baud_ || !this->lp_autobaud_.searching())
    return true;
  const uint32_t now = App.get_loop_component_start_time();
  // The scan checks the whole frame itself: the header before the payload and the checksum after it
  if (this->lp_autobaud_.accept_frame(buffer - TuyaLength::PAYLOAD_AT, len + TuyaLength::PAYLOAD_AT + 1, now)) {
    ESP_LOGI(LP_TAG, "MCU baud rate found: %" PRIu32, this->lp_autobaud_.baud());
    return true;
  }
  // The rate is right, but the product info is still needed
  ESP_LOGD(LP_TAG, "Baud rate scan: CMD 0x%02X is not the product info", command);
  this->lp_autobaud_.probe_again(now);
  return false;
}

void TuyaUART::dump_low_power_autobaud_() {
  if (!this->auto_baud_)
    return;
  if (this->lp_autobaud_.locked()) {
    ESP_LOGCONFIG(TAG, "  Auto baud: found %" PRIu32, this->lp_autobaud_.baud());
  } else {
    ESP_LOGCONFIG(TAG, "  Auto baud: searching");
  }
}

}  // namespace esphome::tuya

#endif  // USE_TUYA_LOW_POWER_AUTO_BAUD

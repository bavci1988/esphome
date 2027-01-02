#include "esphome/core/defines.h"

#ifdef USE_TUYA_LOW_POWER_AUTO_BAUD

#include "tuya_low_power.h"

#include <cinttypes>

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32
#include "esphome/components/uart/uart_component_esp_idf.h"
#endif
#ifdef USE_LIBRETINY
#include "esphome/components/uart/uart_component_libretiny.h"
#endif

namespace esphome::tuya {

ESPHOME_LOG_TAG(TAG, "tuya");  // dump_config, like the lines around it
ESPHOME_LOG_TAG(LP_TAG, "tuya.low_power");

// In the .cpp: tuya_low_power.h includes this header, and the product info parser lives there
bool TuyaLowPowerAutoBaud::frame_received(uint8_t command, const uint8_t *payload, size_t len, uint32_t now) {
  if (this->state_ != State::STATE_SEARCHING || !this->waiting_)
    return false;
  if (command == LP_CMD_PRODUCT) {
    // An empty CMD01 is the module's own probe, echoed from TX to RX
    if (len == 0)
      return false;
    TuyaLowPowerProductInfo product{};
    if (product.parse(payload, len)) {
      this->state_ = State::STATE_LOCKED;
      this->waiting_ = false;
      return true;
    }
  }
  this->rate_proven_ = true;
  this->heard_at_ms_ = now;
  this->silent_probes_ = 0;
  return false;
}

bool TuyaLowPowerUART::start_low_power_autobaud_() {
  if (!this->lp_autobaud_.enabled())
    return false;
#ifdef USE_LIBRETINY
  // Validation allows only the uart component's own UART here. Its load_settings() changes nothing on a software
  // port, so the scan could lock a rate that was never set: the configured rate is used instead.
  if (static_cast<uart::LibreTinyUARTComponent *>(this->parent_)->get_hw_serial_number() < 0) {
    ESP_LOGW(LP_TAG, "auto_baud needs a hardware UART; using the configured %" PRIu32 " baud",
             this->parent_->get_baud_rate());
    this->status_set_warning(LOG_STR("auto_baud needs a hardware UART"));
    return false;
  }
#endif
  // The scan starts at the configured rate when it is one of the two
  this->lp_autobaud_.start(this->parent_->get_baud_rate());
  return true;
}

bool TuyaLowPowerUART::set_low_power_baud_rate_(uint32_t baud) {
  this->parent_->set_baud_rate(baud);
  this->reader_.reset();  // A partial frame read at the old rate
#ifdef USE_ESP32
  // Validation allows only the uart component's own UART here. This keeps its driver and buffers.
  if (static_cast<uart::IDFUARTComponent *>(this->parent_)->apply_settings_live() != ESP_OK)
    return false;
#elif defined(USE_ESP8266) || defined(USE_LIBRETINY)
  // ESP8266 restarts the hardware or software UART; LibreTiny changes the rate of the running hardware port, which
  // start_low_power_autobaud_() checked. The slow pace of the scan keeps this rare.
  this->parent_->load_settings(false);
#endif
  // Bytes received at the old rate could still form an answer that locks the wrong rate
  this->discard_available();
  return true;  // Validation allows auto_baud only on these platforms; the host tests only set the rate
}

bool TuyaLowPowerUART::poll_low_power_autobaud_() {
  if (!this->lp_autobaud_.searching())
    return true;
  // The probe waits for its wake pulse; its timeout starts when it goes out (low_power_autobaud_probe_sent_)
  if (this->lp_probe_pending_ != ProductProbe::PRODUCT_PROBE_NONE)
    return false;
  const uint32_t now = App.get_loop_component_start_time();
  if (!this->lp_autobaud_.probe_due(now, this->reader_.receiving()))
    return false;
  const uint32_t baud = this->lp_autobaud_.baud();
  if (this->parent_->get_baud_rate() != baud && !this->set_low_power_baud_rate_(baud)) {
    // The UART kept the old rate: after a probe time the scan moves back to it
    ESP_LOGW(LP_TAG, "Cannot set the MCU UART to %" PRIu32 " baud", baud);
    this->lp_autobaud_.probe_sent(now);
    return false;
  }
  this->send_low_power_product_query_(true);
  return false;
}

void TuyaLowPowerUART::low_power_autobaud_probe_sent_() {
  if (!this->lp_autobaud_.searching())
    return;
  this->lp_autobaud_.probe_sent(App.get_loop_component_start_time());
  ESP_LOGV(LP_TAG, "Product query at %" PRIu32 " baud", this->lp_autobaud_.baud());
  if (this->lp_autobaud_.slow() && !this->status_has_warning()) {
    ESP_LOGW(LP_TAG,
             "No product info at 9600 or 115200 baud; asking every %" PRIu32 " s, other rate every %" PRIu32 " min",
             TuyaLowPowerAutoBaud::SLOW_PROBE_TIMEOUT_MS / 1000,
             TuyaLowPowerAutoBaud::SLOW_PROBE_TIMEOUT_MS * TuyaLowPowerAutoBaud::SLOW_RATE_PROBES / 60000);
    this->status_set_warning(LOG_STR("MCU baud rate not found"));
  }
}

bool TuyaLowPowerUART::low_power_autobaud_frame_(uint8_t command, const uint8_t *buffer, size_t len) {
  if (!this->lp_autobaud_.searching())
    return true;
  if (this->lp_autobaud_.frame_received(command, buffer, len, App.get_loop_component_start_time())) {
    ESP_LOGI(LP_TAG, "MCU baud rate found: %" PRIu32, this->lp_autobaud_.baud());
    return true;
  }
  ESP_LOGV(LP_TAG, "Baud rate scan: CMD 0x%02X is not the product info", command);
  return false;
}

void TuyaLowPowerUART::dump_low_power_autobaud_() {
  if (this->lp_autobaud_.locked()) {
    ESP_LOGCONFIG(TAG, "  Auto baud: found %" PRIu32, this->lp_autobaud_.baud());
  } else if (this->lp_autobaud_.searching()) {
    ESP_LOGCONFIG(TAG, "  Auto baud: searching");
  }
}

}  // namespace esphome::tuya

#endif  // USE_TUYA_LOW_POWER_AUTO_BAUD

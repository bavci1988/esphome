#include "tuya_host.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT) && defined(USE_LIBRETINY_POWER_MANAGEMENT_TUYA) && \
    defined(USE_TUYA_LOW_POWER)

#include <libretiny.h>
#ifdef USE_XR806
#include <xr806_pm.h>
#endif

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "standby_ota.h"
#include "tuya_wake_lines.h"

namespace esphome::libretiny_power_management {

ESPHOME_LOG_TAG(TAG, "libretiny_pm.tuya");

#ifdef USE_LIBRETINY_VARIANT_BK7236
// The usual Tuya wake line of a T3-U module, used until the MCU's product info names one
static constexpr int8_t DEFAULT_MCU_WAKE = 16;
#else
static constexpr int8_t DEFAULT_MCU_WAKE = -1;
#endif

void TuyaHost::setup() {
  this->controller_ = standby_controller();
  if (this->controller_ == nullptr || !this->controller_->register_participant(this)) {
    this->mark_failed(LOG_STR("Cannot register the Tuya MCU as standby participant"));
    return;
  }
  this->registered_ = true;
  // The MCU may still sleep after a module restart and answer CMD01 only after a pulse on its wake line, which
  // the product info names: use the line learned before
  this->wake_pref_ = global_preferences->make_preference<WakeLinesPref>(fnv1_hash("tuya_mcu_wake_lines"));
  if (this->wake_pref_.load(&this->saved_) && this->saved_.mcu_wake >= 0) {
    this->set_mcu_wake_(this->saved_.mcu_wake, this->saved_.active_high != 0);
  } else if (DEFAULT_MCU_WAKE >= 0) {
    // Nothing learned yet (first start): the product info confirms or replaces it
    this->set_mcu_wake_(DEFAULT_MCU_WAKE, false);
  }
}

void TuyaHost::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Tuya low_power host:\n"
                "  Wake input: %d\n"
                "  MCU wake output: %d",
                this->wake_input_, this->mcu_wake_created_ ? this->mcu_wake_.get_pin() : -1);
}

bool TuyaHost::ota_busy() const {
#ifdef USE_OTA_STATE_LISTENER
  // An update that runs or waits for its reboot. The guard's vote is not used: it reads busy whenever no standby is
  // being prepared, which would refuse every request.
  return StandbyOTAGuard::update_busy();
#else
  return false;
#endif
}

void TuyaHost::request_standby(bool requested) {
  // The hub ends a standby to send to the MCU; its answer must not find the receiver off
  if (!requested)
    this->set_mcu_rx_(true);
  this->controller_->request_standby(requested);
}

bool TuyaHost::prepare_for_standby() {
  // Right after agreeing to sleep the MCU may still hold its wake line: wait instead of refusing. Chips that sleep on
  // request check the pin themselves when it is armed.
  if (this->wake_input_ >= 0 && !this->controller_->sleeps_on_request() && !this->wake_in_.digital_read())
    return false;
  return this->tuya_->low_power_prepare_for_standby();
}

void TuyaHost::standby_cancelled() {
  this->set_mcu_rx_(true);
  this->tuya_->low_power_standby_cancelled();
}

void TuyaHost::standby_resumed(const StandbyResume &event) {
  this->set_mcu_rx_(true);
  this->tuya_->low_power_standby_resumed(event.expected_source, event.wake_gpio, event.wake_timer);
}

uint32_t TuyaHost::uart_rx_error_count() const {
#ifdef USE_XR806
  const int8_t port = this->uart_->get_hw_serial_number();
  return port >= 0 ? xr806_uart_rx_errors(port) : 0;
#else
  return 0;
#endif
}

void TuyaHost::wake_isr(TuyaHost *arg) {
  // The MCU sends right after its wake pulse, before the main loop runs
  arg->set_mcu_rx_(true);
  arg->controller_->wake_from_isr();
}

void TuyaHost::set_mcu_rx_(bool enable) {
  if (this->rx_off_ == !enable)
    return;
  const int8_t port = this->uart_->get_hw_serial_number();
  // Chips that cannot switch the receiver keep it on
  if (port >= 0 && lt_uart_set_rx_enabled(port, enable))
    this->rx_off_ = !enable;
}

int TuyaHost::configure_wake_lines(int wake_gpio, int mcu_wake_gpio, bool mcu_wake_active_high,
                                   bool create_mcu_wake_output) {
#ifdef USE_LIBRETINY_VARIANT_BK7236
  const TuyaWakeLines lines{
      map_tuya_wake_line_bk7236(wake_gpio, wake_gpio >= 0 && pinInfo(wake_gpio) != nullptr),
      map_tuya_wake_line_bk7236(mcu_wake_gpio, mcu_wake_gpio >= 0 && pinInfo(mcu_wake_gpio) != nullptr)};
#else
  const TuyaWakeLines lines = map_tuya_wake_lines_xr806(wake_gpio, mcu_wake_gpio);
#endif
  if (create_mcu_wake_output && lines.mcu_wake >= 0) {
    this->set_mcu_wake_(static_cast<int8_t>(lines.mcu_wake), mcu_wake_active_high);
    ESP_LOGI(TAG, "MCU wake output from product info: GPIO%d", lines.mcu_wake);
    const WakeLinesPref current{static_cast<int8_t>(lines.mcu_wake), static_cast<uint8_t>(mcu_wake_active_high)};
    if (current.mcu_wake != this->saved_.mcu_wake || current.active_high != this->saved_.active_high) {
      // Written only when the MCU names other lines (another MCU board), not on every start
      this->saved_ = current;
      this->wake_pref_.save(&current);
    }
  }
  if (lines.wake_input >= 0 && this->wake_input_ < 0) {
    this->wake_input_ = static_cast<int8_t>(lines.wake_input);
    if (this->controller_->sleeps_on_request()) {
      // The MCU pulls its line low to wake the module; the chip arms the pin for each sleep
      if (!this->controller_->has_wake_pin())
        this->controller_->set_wake_pin(static_cast<uint8_t>(lines.wake_input), true);
    } else {
      // The interrupt also wakes the chip from light sleep
      this->wake_in_.set_pin(static_cast<uint8_t>(lines.wake_input));
      this->wake_in_.set_flags(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
      this->wake_in_.setup();
      this->wake_in_.attach_interrupt(&TuyaHost::wake_isr, this, gpio::INTERRUPT_FALLING_EDGE);
    }
    ESP_LOGI(TAG, "Standby wake input from product info: GPIO%d", lines.wake_input);
  }
  if (this->wake_input_ < 0)
    ESP_LOGW(TAG, "MCU wake lines wk=%d mwk=%d have no known pins on this module", wake_gpio, mcu_wake_gpio);
  return this->wake_input_;
}

void TuyaHost::set_mcu_wake_(int8_t pin, bool active_high) {
  this->mcu_wake_.set_pin(static_cast<uint8_t>(pin));
  this->mcu_wake_.set_inverted(!active_high);
  this->mcu_wake_.set_flags(gpio::FLAG_OUTPUT);
  this->mcu_wake_created_ = true;
}

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT && USE_LIBRETINY_POWER_MANAGEMENT_TUYA && USE_TUYA_LOW_POWER

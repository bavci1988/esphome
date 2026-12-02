#pragma once

#include "esphome/core/defines.h"

#if defined(USE_LIBRETINY_POWER_MANAGEMENT) && defined(USE_LIBRETINY_POWER_MANAGEMENT_TUYA)

#include "esphome/components/libretiny/gpio_arduino.h"
#include "esphome/components/tuya/tuya_uart.h"
#include "esphome/components/uart/uart_component_libretiny.h"
#include "esphome/core/component.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"
#include "standby_controller.h"

namespace esphome::libretiny_power_management {

#ifdef USE_TUYA_LOW_POWER

/// Connects a Tuya hub running protocol low_power to the standby controller: the MCU decides when the module may
/// sleep. It owns the MCU UART (the hub's handshake prepares the standby), learns the wake lines from the MCU's
/// product info, and keeps the UART receiver off while the MCU sleeps, because a sleeping MCU puts noise on its TX
/// line.
class TuyaHost final : public Component, public tuya::TuyaLowPowerHost, public StandbyParticipant {
 public:
  TuyaHost(tuya::TuyaUART *tuya, uart::LibreTinyUARTComponent *uart) : tuya_(tuya), uart_(uart) {
    // With a host, the MCU decides when the module may sleep: no standby until it is in sync
    standby_policy().require_external_mcu(true);
  }

  void setup() override;
  void dump_config() override;
  // Before the hub's setup() (LATE) reads mcu_wake_output()
  float get_setup_priority() const override { return setup_priority::DATA; }

  // tuya::TuyaLowPowerHost
  void set_mcu_synchronized(bool synchronized) override { standby_policy().set_mcu_synchronized(synchronized); }
  bool ota_busy() const override;
  bool standby_supported() const override { return this->registered_; }
  int standby_wake_pin() const override { return this->wake_input_; }
  bool standby_requires_external_sync() const override { return true; }
  bool standby_may_quiesce() const override { return this->controller_->may_quiesce(); }
  bool standby_services_quiesced() const override { return this->controller_->services_quiesced(); }
  void request_preflight(bool requested) override { this->controller_->request_preflight(requested); }
  bool preflight_requested() const override { return this->controller_->preflight_requested(); }
  void request_standby(bool requested) override;
  bool standby_requested() const override { return standby_policy().standby_requested(); }
  bool network_quiescing() const override { return standby_policy().network_quiescing(); }
  // Fork version of the Tuya component (until the PR version has these): the MCU's consent is kept while the link
  // stays up, and the hub counts the MCU UART's receive errors
  bool standby_keeps_network() const override { return this->controller_->stay_connected(); }
  uint32_t uart_rx_error_count() const override;
  int configure_wake_lines(int wake_gpio, int mcu_wake_gpio, bool mcu_wake_active_high,
                           bool create_mcu_wake_output) override;
  uint32_t standby_blockers() const override { return standby_policy().blockers(); }
  GPIOPin *mcu_wake_output() override { return this->mcu_wake_created_ ? &this->mcu_wake_ : nullptr; }

  // StandbyParticipant: the MCU UART owner
  bool owns_uart() const override { return true; }
  bool prepare_for_standby() override;
  bool commit_check() override;
  void standby_committing() override;
  void standby_cancelled() override;
  void standby_resumed(const StandbyResume &event) override;

 protected:
  struct WakeLinesPref {
    int8_t mcu_wake{-1};
    uint8_t active_high{0};
  };

  static void wake_isr(TuyaHost *arg);
  void set_mcu_wake_(int8_t pin, bool active_high);
  void set_mcu_rx_(bool enable);
  void set_mcu_rx_isr_(bool enable);

  tuya::TuyaUART *tuya_;
  uart::LibreTinyUARTComponent *uart_;
  StandbyController *controller_{nullptr};
  libretiny::ArduinoInternalGPIOPin wake_in_;
  libretiny::ArduinoInternalGPIOPin mcu_wake_;
  ESPPreferenceObject wake_pref_;
  // lt_uart_activity() of the MCU UART when the hub agreed to the standby; commit_check() compares it
  uint32_t uart_activity_{0};
  WakeLinesPref saved_{};
  int8_t wake_input_{-1};
  bool mcu_wake_created_{false};
  bool registered_{false};
  volatile bool rx_off_{false};
};

#else

/// Stands in when the hub does not run protocol low_power, so the log says why the MCU cannot decide.
class TuyaHost final : public Component {
 public:
  TuyaHost(tuya::TuyaUART * /*tuya*/, uart::LibreTinyUARTComponent * /*uart*/) {}
  void setup() override { this->mark_failed(LOG_STR("The tuya hub needs protocol: low_power")); }
};

#endif  // USE_TUYA_LOW_POWER

}  // namespace esphome::libretiny_power_management

#endif  // USE_LIBRETINY_POWER_MANAGEMENT && USE_LIBRETINY_POWER_MANAGEMENT_TUYA

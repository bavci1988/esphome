#pragma once

#include <cstdint>

namespace esphome::tuya {

/// Watches the RX error count of the MCU UART (TuyaLowPowerHost::uart_rx_error_count()). Errors while auto_baud
/// probes a wrong rate are expected and not reported.
class TuyaLowPowerUartErrors final {
 public:
  void reset(uint32_t total) { this->observed_ = total; }
  bool observe(uint32_t total, bool autobaud_searching) {
    const bool changed = total != this->observed_;
    this->observed_ = total;
    return changed && !autobaud_searching;
  }
  bool unchanged(uint32_t total) const { return total == this->observed_; }

 private:
  uint32_t observed_{0};
};

}  // namespace esphome::tuya

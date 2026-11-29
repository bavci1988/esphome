#pragma once

// Shared by the low_power tests: frames on the wire, a UART that records them and a pin that records its level.
#ifndef USE_TUYA_LOW_POWER
#define USE_TUYA_LOW_POWER
#endif

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "esphome/components/tuya/tuya_uart.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/core/gpio_pin.h"

namespace esphome::tuya::testing {

struct Frame {
  uint8_t version;
  uint8_t command;
  std::vector<uint8_t> payload;
};

inline std::vector<uint8_t> encode(const Frame &f) {
  std::vector<uint8_t> out{0x55,
                           0xAA,
                           f.version,
                           f.command,
                           static_cast<uint8_t>(f.payload.size() >> 8),
                           static_cast<uint8_t>(f.payload.size())};
  out.insert(out.end(), f.payload.begin(), f.payload.end());
  uint8_t sum = 0;
  for (uint8_t b : out)
    sum += b;
  out.push_back(sum);
  return out;
}

inline std::vector<uint8_t> bytes(const std::string &s) { return {s.begin(), s.end()}; }

// A version-0 full status: one report with every datapoint the session waits for, each acknowledged on its own.
// The sleep window (DP102) and the heating program (DP107) are raw values of a fixed size.
inline std::vector<uint8_t> full_status() {
  std::vector<uint8_t> payload;
  for (uint8_t id : TuyaLowPowerSession::FULL_STATUS_DPS) {
    const uint8_t size = id == 102 ? 4 : id == 107 ? 32 : 1;
    payload.insert(payload.end(), {id, static_cast<uint8_t>(size == 1 ? 0x01 : 0x00), 0x00, size});
    payload.insert(payload.end(), size, 0x00);
  }
  return payload;
}
inline constexpr size_t FULL_STATUS_ACKS = TuyaLowPowerSession::FULL_STATUS_DPS.size();

// Each frame as its command followed by its payload
using Frames = std::vector<std::vector<uint8_t>>;

class MockUART : public uart::UARTComponent {
 public:
  std::vector<uint8_t> rx;
  std::vector<uint8_t> tx;

  void write_array(const uint8_t *data, size_t len) override { this->tx.insert(this->tx.end(), data, data + len); }
  bool read_array(uint8_t *data, size_t len) override {
    if (this->rx.size() < len)
      return false;
    std::copy(this->rx.begin(), this->rx.begin() + len, data);
    this->rx.erase(this->rx.begin(), this->rx.begin() + len);
    return true;
  }
  size_t available() override { return this->rx.size(); }
  bool peek_byte(uint8_t *data) override {
    if (this->rx.empty())
      return false;
    *data = this->rx.front();
    return true;
  }
  uart::UARTFlushResult flush() override { return this->flush_result; }
  uart::UARTFlushResult flush_result{uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS};
  void check_logger_conflict() override {}
#if defined(USE_ESP8266) || defined(USE_ESP32) || defined(USE_LIBRETINY)
  void load_settings(bool dump_config) override {}
#endif

  // The frames sent since the last call
  std::vector<Frame> sent() {
    std::vector<Frame> frames;
    size_t i = 0;
    while (i + 7 <= this->tx.size()) {
      const size_t len = (this->tx[i + 4] << 8) | this->tx[i + 5];
      if (this->tx[i] != 0x55 || this->tx[i + 1] != 0xAA || i + 7 + len > this->tx.size())
        break;
      frames.push_back({this->tx[i + 2], this->tx[i + 3], {this->tx.begin() + i + 6, this->tx.begin() + i + 6 + len}});
      i += 7 + len;
    }
    this->tx.clear();
    return frames;
  }
};

// Records the level of the wake line to the MCU
class FakePin final : public GPIOPin {
 public:
  void setup() override {}
  void pin_mode(gpio::Flags flags) override {}
  gpio::Flags get_flags() const override { return gpio::FLAG_OUTPUT; }
  bool digital_read() override { return this->level; }
  void digital_write(bool value) override {
    this->level = value;
    this->pulses += value ? 1 : 0;
  }
  bool level{false};
  int pulses{0};
};

}  // namespace esphome::tuya::testing

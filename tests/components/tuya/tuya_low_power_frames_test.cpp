#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "esphome/components/tuya/tuya_low_power.h"
#include "esphome/components/uart/uart_component.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"

// Drives whole frames through TuyaLowPowerUART with the low_power protocol: handshake, write queue and recovery.
namespace esphome::tuya::testing {

namespace {

struct Frame {
  uint8_t version;
  uint8_t command;
  std::vector<uint8_t> payload;
};

std::vector<uint8_t> encode(const Frame &f) {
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

std::vector<uint8_t> bytes(const std::string &s) { return {s.begin(), s.end()}; }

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
  // Bytes that arrive after the read of a loop pass: available() counts them from its next call on
  std::vector<uint8_t> late;
  int late_skip{0};  // available() calls that come before the read and leave the late bytes out
  size_t available() override {
    const size_t count = this->rx.size();
    if (this->late_skip > 0) {
      --this->late_skip;
      return count;
    }
    this->rx.insert(this->rx.end(), this->late.begin(), this->late.end());
    this->late.clear();
    return count;
  }
  bool peek_byte(uint8_t *data) override {
    if (this->rx.empty())
      return false;
    *data = this->rx.front();
    return true;
  }
  uart::UARTFlushResult flush() override { return this->flush_result; }
  uart::UARTFlushResult flush_result{uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS};
  bool is_connected() override { return this->connected; }
  bool connected{true};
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

class TuyaLowPowerFrames : public ::testing::Test {
 protected:
  void SetUp() override {
    this->tuya_.set_uart_parent(&this->uart_);
    this->tuya_.add_on_mcu_ready_callback([this]() { this->ready_count_++; });
    this->step_(0);
    this->tuya_.setup();
  }

  // The network status interval (id 0) must not outlive this TuyaLowPowerUART into a later test
  void TearDown() override {
    App.scheduler.cancel_interval(&this->tuya_, uint32_t{0});
    App.scheduler.call(millis());
  }

  // One loop pass at loop time now. Commands keep a 10 ms gap measured with millis(), so wait that long first.
  void step_(uint32_t now) {
    std::this_thread::sleep_for(std::chrono::milliseconds(12));
    LoopBlockingGuard{nullptr, nullptr, now};
    this->tuya_.loop();
  }

  void receive_(uint32_t now, const Frame &frame) {
    const auto raw = encode(frame);
    this->uart_.rx.insert(this->uart_.rx.end(), raw.begin(), raw.end());
    this->step_(now);
  }

  // Product info of a version-0 or version-3 MCU, after the module asked for it
  void handshake_(uint8_t version, const std::string &product = R"({"p":"abcdefgh","v":"1.0.0"})") {
    auto sent = this->uart_.sent();
    ASSERT_EQ(sent.size(), 1u);
    EXPECT_EQ(sent[0].command, 0x01);
    this->receive_(100, {version, 0x01, bytes(product)});
    this->step_(110);
  }

  // A version-0 MCU with the sleep mode of the TRV16 (sm=1): network state, its ACK and one report
  void sync_version_zero_(const std::string &product) {
    this->handshake_(0, product);
    this->receive_(200, {0x00, 0x02, {}});
    this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
    this->step_(800);
    ASSERT_EQ(this->ready_count_, 1);
    this->uart_.sent();
  }

  // A version-3 MCU: working mode, then the full status that its CMD08 asks for
  void sync_version_three_(const std::string &product) {
    this->handshake_(3, product);
    this->receive_(200, {0x03, 0x02, {}});
    this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
    this->step_(800);
    ASSERT_EQ(this->ready_count_, 1);
    this->uart_.sent();
  }

  // The frames sent since the last call
  Frames sent_() {
    Frames frames;
    for (const auto &f : this->uart_.sent()) {
      frames.push_back({f.command});
      frames.back().insert(frames.back().end(), f.payload.begin(), f.payload.end());
    }
    return frames;
  }

  // Loop passes until the module has sent count frames, for example once a wake pulse is over
  Frames wait_for_frames_(uint32_t now, size_t count = 1) {
    Frames sent;
    for (int i = 0; i < 20 && sent.size() < count; i++) {
      this->step_(now);
      for (auto &frame : this->sent_())
        sent.push_back(std::move(frame));
    }
    return sent;
  }

  // Runs the network status interval (every second, in real time) until the module sends something. The host
  // scheduler takes its time from the clock and sets the loop time to now.
  Frames network_interval_(uint32_t now) {
    for (int i = 0; i < 150; i++) {
      App.scheduler.call(now);
      this->step_(now);
      auto sent = this->sent_();
      if (!sent.empty())
        return sent;
    }
    return {};
  }

  // A version-3 MCU in sync after its full status at 300
  void synchronize_v3_() {
    this->handshake_(3);
    this->uart_.sent();
    this->receive_(200, {0x03, 0x02, {}});
    this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
    this->step_(800);
    this->uart_.sent();
    ASSERT_EQ(this->ready_count_, 1);
  }

  // A synchronized version-3 MCU restarts at 1000 and sends its full status again (only datapoint 2) at 1200
  void restart_v3_() {
    this->receive_(1000, {0x03, 0x00, {0x00}});
    this->step_(1010);
    this->uart_.sent();
    this->receive_(1100, {0x03, 0x02, {}});
    this->receive_(1200, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
    this->step_(1700);
    this->uart_.sent();
  }

  MockUART uart_;
  TuyaLowPowerUART tuya_;
  int ready_count_{0};
};

// The MCU's wake line wk=20 is the host's wake input 5
const std::string V0_SLEEP_PRODUCT = R"({"p":"abcdefgh","v":"1.3.1","wk":20,"mwk":28,"sm":1})";
const std::string V3_SLEEP_PRODUCT = R"({"p":"abcdefgh","v":"1.0.9","sm":2,"wk":20,"mwk":16})";

class FakeHost final : public TuyaLowPowerHost {
 public:
  void set_mcu_synchronized(bool synchronized) override { this->synchronized = synchronized; }
  bool ota_busy() const override { return this->ota; }
  bool standby_supported() const override { return true; }
  int standby_wake_pin() const override { return 5; }
  bool standby_requires_external_sync() const override { return true; }
  bool standby_may_quiesce() const override { return true; }
  bool standby_services_quiesced() const override { return this->quiesced; }
  void request_preflight(bool requested) override { this->preflight = requested; }
  bool preflight_requested() const override { return this->preflight; }
  void request_standby(bool requested) override { this->standby = requested; }
  bool standby_requested() const override { return this->standby; }
  bool network_quiescing() const override { return false; }
  bool standby_keeps_network() const override { return this->keeps_network; }
  uint32_t uart_rx_error_count() const override { return this->rx_errors; }
  int configure_wake_lines(int wake_gpio, int /*mcu_wake_gpio*/, bool /*mcu_wake_active_high*/,
                           bool create_mcu_wake_output) override {
    this->output_created = create_mcu_wake_output;
    return wake_gpio == 20 ? 5 : -1;
  }
  // Like a host that learns the wake line from the product info only
  GPIOPin *mcu_wake_output() override { return this->output_created ? this->wake_output : nullptr; }

  GPIOPin *wake_output{nullptr};
  bool output_created{false};

  bool synchronized{false};
  bool ota{false};
  bool quiesced{true};
  bool preflight{false};
  bool standby{false};
  bool keeps_network{false};
  uint32_t rx_errors{0};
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

class TuyaLowPowerSleep : public TuyaLowPowerFrames {
 protected:
  void SetUp() override {
    this->tuya_.set_low_power_host(&this->host_);
    TuyaLowPowerFrames::SetUp();
  }

  FakeHost host_;
};

// With auto_baud; the UART is configured for 9600 baud. The host has no load_settings(), so only the rate is set.
class TuyaLowPowerAutoBaudFrames : public TuyaLowPowerFrames {
 protected:
  void SetUp() override {
    this->uart_.set_baud_rate(9600);
    this->tuya_.enable_auto_baud();
    TuyaLowPowerFrames::SetUp();
  }

  // One probe goes out at this loop time, at the given rate
  void expect_probe_(uint32_t now, uint32_t baud) {
    this->step_(now);
    auto sent = this->uart_.sent();
    ASSERT_EQ(sent.size(), 1u);
    EXPECT_EQ(sent[0].command, 0x01);
    EXPECT_EQ(this->uart_.get_baud_rate(), baud);
  }
};

class TuyaLowPowerAutoBaudWakeFrames : public TuyaLowPowerAutoBaudFrames {
 protected:
  void SetUp() override {
    this->tuya_.set_mcu_wake_pin(&this->wake_pin_);
    TuyaLowPowerAutoBaudFrames::SetUp();
  }

  // Steps 10 ms of loop time at a time until the probe goes out after its wake pulse; returns that loop time
  uint32_t probe_after_pulse_(uint32_t now, uint32_t baud) {
    this->step_(now);
    EXPECT_TRUE(this->wake_pin_.level);
    EXPECT_EQ(this->uart_.get_baud_rate(), baud);
    for (int i = 0; i < 20 && this->uart_.tx.empty(); ++i) {
      now += 10;
      this->step_(now);
    }
    auto sent = this->uart_.sent();
    EXPECT_EQ(sent.size(), 1u);
    EXPECT_FALSE(this->wake_pin_.level);
    return now;
  }

  FakePin wake_pin_;
};

// The module with a wake line: commands to a silent MCU wait for a wake pulse (50 ms) that runs in real time.
class TuyaLowPowerWakeFrames : public TuyaLowPowerFrames {
 protected:
  static constexpr uint32_t PULSE_MS = 50;

  void SetUp() override {
    this->tuya_.set_mcu_wake_pin(&this->pin_);
    TuyaLowPowerFrames::SetUp();
    // The product query waits for the wake pulse of setup()
    this->finish_pulse_(0);
  }

  void finish_pulse_(uint32_t now) {
    std::this_thread::sleep_for(std::chrono::milliseconds(PULSE_MS + 10));
    this->step_(now);
  }

  // In sync; the MCU then falls asleep
  void synchronize_asleep_v3_() {
    this->synchronize_v3_();
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }

  FakePin pin_;
};

}  // namespace

TEST_F(TuyaLowPowerFrames, VersionZeroRecoversAfterAckTimeout) {
  this->handshake_(0);
  // The host build is online, so the module reports "connected to the cloud"
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  EXPECT_EQ(sent[0].payload, std::vector<uint8_t>{0x04});

  // No ACK: after the timeout the module asks for the product info directly, 500 ms later
  this->step_(110 + 1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  EXPECT_TRUE(this->tuya_.status_has_warning());
  this->step_(110 + 1500 + 500);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x01);

  // The MCU answers: the network state goes out again and its ACK ends the recovery
  this->receive_(2200, {0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->step_(2210);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  this->receive_(2300, {0x00, 0x02, {}});
  EXPECT_TRUE(this->uart_.sent().empty());
  EXPECT_TRUE(this->tuya_.status_has_warning());  // Until the full status is in

  // The full status follows as CMD05 reports; the MCU is ready once they have been quiet for 500 ms
  this->receive_(2400, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
  EXPECT_EQ(this->uart_.sent().size(), 1u);  // its ACK
  this->step_(2899);
  EXPECT_EQ(this->ready_count_, 0);
  this->step_(2900);
  EXPECT_EQ(this->ready_count_, 1);
  EXPECT_FALSE(this->tuya_.status_has_warning());
}

TEST_F(TuyaLowPowerFrames, VersionThreeWriteIsAnsweredOnlyByAReportOfItsDatapoint) {
  this->synchronize_v3_();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(900);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  this->tuya_.set_integer_datapoint_value(2, 7);
  // The MCU pushes a change of another datapoint: the write still waits for its answer, so the next one waits too
  this->receive_(950, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x09}});
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->receive_(1600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(2200);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload[0], 0x02);
}

// A frame of another version is rejected, so a real frame inside it is still found
TEST_F(TuyaLowPowerFrames, FrameOfAnotherVersionIsSearchedForFrames) {
  this->uart_.sent();
  this->receive_(100, {0x01, 0x05, encode({0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")})});
  this->step_(110);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
}

TEST_F(TuyaLowPowerFrames, VersionZeroAcksOnlyValidReports) {
  this->handshake_(0);
  this->uart_.sent();
  // A bitmask datapoint must be 1, 2 or 4 bytes: the whole frame gets no ACK
  this->receive_(200, {0x00, 0x05, {0x07, 0x05, 0x00, 0x03, 0x01, 0x02, 0x03}});
  EXPECT_TRUE(this->uart_.sent().empty());
  // Each datapoint of a valid report is acknowledged on its own
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 2u);
  EXPECT_EQ(sent[0].command, 0x05);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x00, 0x01}));
  EXPECT_EQ(sent[1].payload, (std::vector<uint8_t>{0x00, 0x02}));
}

TEST_F(TuyaLowPowerFrames, VersionThreeHandshakeAndWrites) {
  this->handshake_(3);
  // Version 3: CMD02 is the empty working-mode query; its answer may carry two pin bytes
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  EXPECT_TRUE(sent[0].payload.empty());
  this->receive_(200, {0x03, 0x02, {0x0E, 0x0F}});
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 2u);
  EXPECT_EQ(sent[0].command, 0x03);
  EXPECT_EQ(sent[1].command, 0x08);

  // The full status arrives: the MCU is ready, once
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);  // The status is complete once its frames have been quiet for 500 ms
  EXPECT_EQ(this->ready_count_, 1);

  // Two writes: the second waits until the MCU's CMD07 confirms the first
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(1400);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}));
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->receive_(1600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(1610);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload[0], 0x02);
  this->receive_(1700, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}});
  EXPECT_EQ(this->ready_count_, 1);

  // A restarted MCU gets the working-mode handshake again
  this->receive_(1800, {0x03, 0x00, {0x00}});
  this->step_(1810);
  bool mode_query = false;
  for (const auto &f : this->uart_.sent())
    mode_query |= f.command == 0x02;
  EXPECT_TRUE(mode_query);
}

TEST_F(TuyaLowPowerFrames, VersionThreeWriteWithoutReportNeedsNoResync) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);  // The status is complete once its frames have been quiet for 500 ms
  this->uart_.sent();

  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  // A second write waits while the first one waits for its report
  this->tuya_.set_integer_datapoint_value(2, 9);
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  // MCU firmware 1.0.9 applies some writes without a CMD07: the module asks for the state, no product query
  this->step_(1400 + 1500);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  // The answer shows the new value; the waiting write goes out once the status series has been quiet
  this->receive_(3000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(3010);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->step_(3510);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload[0], 0x02);
  EXPECT_EQ(this->ready_count_, 1);
}

TEST_F(TuyaLowPowerFrames, VersionThreeSlowStatusAfterUnreportedWriteKeepsPolling) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();

  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->step_(1400 + 1500);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  // The answer to that CMD08 comes more than 3 s after the write: still a reply, not a report of the MCU's own
  this->receive_(4500, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(5000);
  this->uart_.sent();
  // So the module keeps asking for the status, 60 s after that answer
  this->step_(4500 + 60000);
  this->step_(4500 + 60010);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, VersionThreeStatusInSeveralFramesIsCompleteWhenQuiet) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  // MCU firmware 1.0.9 answers CMD08 with three CMD07 frames and a CMD25 between them
  this->receive_(300, {0x03, 0x07, {0x1F, 0x00, 0x00, 0x04, 0x06, 0x00, 0x00, 0xC8}});
  this->receive_(310, {0x03, 0x25, {}});
  this->receive_(320, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x03, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00}});
  EXPECT_EQ(this->ready_count_, 0);
  this->receive_(330, {0x03, 0x07, {0x14, 0x01, 0x00, 0x01, 0x00}});
  this->step_(829);
  EXPECT_EQ(this->ready_count_, 0);
  this->step_(830);
  EXPECT_EQ(this->ready_count_, 1);
}

TEST_F(TuyaLowPowerFrames, SleepRequestsWithoutHostAreBusy) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  // No later grant either
  this->step_(20000);
  EXPECT_TRUE(this->sent_().empty());
}

TEST_F(TuyaLowPowerFrames, VersionThreeSleepRequestsWithoutHostAreBusy) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->step_(20000);
  EXPECT_TRUE(this->sent_().empty());  // No sleep offer
  this->receive_(20100, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x02}}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroCrossedNetworkStateIsSentAgain) {
  this->handshake_(0);
  EXPECT_EQ(this->sent_(), (Frames{{0x02, 0x04}}));
  // The MCU asks to sleep instead of answering CMD02 and sleeps: no ACK timeout, no product query
  this->receive_(200, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  this->step_(2500);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_EQ(this->network_interval_(2600), (Frames{{0x02, 0x04}}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroGrantNotifyAndWake) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  EXPECT_FALSE(this->host_.synchronized);  // Wake guard after the network state
  // Within the wake guard: busy, and granted later without a new request
  this->receive_(1000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  this->step_(5099);
  EXPECT_TRUE(this->sent_().empty());
  this->step_(5100);
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->host_.synchronized);

  // The first standby attempt sends CMD12/01 and is declined; the next one may enter standby
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x01}}));
  this->tuya_.low_power_standby_cancelled();
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());

  // Woken by the MCU's wake line: CMD12/00, then a new wake guard
  this->tuya_.low_power_standby_resumed(true, true);
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}}));
  this->host_.standby = false;
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroKeptNetworkSleepsAgainAfterItsOwnWake) {
  this->host_.keeps_network = true;
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  // The MCU's request ends the wake guard; CMD12/01 follows the consent, so the first attempt goes ahead
  this->receive_(1000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}, {0x12, 0x01}}));
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());

  // A decline by the platform keeps the consent: no CMD12/00, and the standby is asked for again
  this->host_.standby = false;
  this->tuya_.low_power_standby_cancelled();
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());

  // Network data woke the module, not the MCU: it sleeps again without a new request
  this->host_.standby = false;
  this->tuya_.low_power_standby_resumed(true, false);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());

  // A timer wake reads the MCU state through datapoint 106; the write ends the consent
  this->tuya_.low_power_standby_resumed(true, false, true);
  this->step_(1100);
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}}));
  // The write keeps the gap after the direct CMD12
  this->step_(1110);
  EXPECT_EQ(this->sent_(), (Frames{{0x09, 0x6A, 0x01, 0x00, 0x01, 0x01}}));
  EXPECT_FALSE(this->host_.standby);

  // The MCU's wake line still ends a later consent
  this->receive_(1150, {0x00, 0x09, {}});
  this->receive_(1200, {0x00, 0x05, {0x6A, 0x01, 0x00, 0x01, 0x01}});
  this->step_(1700);
  this->sent_();
  this->receive_(9000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}, {0x12, 0x01}}));
  this->tuya_.low_power_standby_resumed(true, true);
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroMcuTrafficEndsTheConsent) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  // Before CMD12/01 a report only ends the consent
  this->receive_(6100, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x05, 0x00, 0x01}}));
  EXPECT_FALSE(this->host_.standby);
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());

  // After CMD12/01 the MCU is told that the module stays awake
  this->receive_(7000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x01}}));
  this->receive_(7100, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}, {0x05, 0x00, 0x01}}));
  EXPECT_FALSE(this->host_.standby);

  // A write from the network ends it too
  this->receive_(13000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(13010);
  EXPECT_FALSE(this->host_.standby);
  EXPECT_FALSE(this->host_.synchronized);
}

TEST_F(TuyaLowPowerSleep, VersionZeroGrantWaitsForTheNetworkServices) {
  this->host_.quiesced = false;
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->host_.preflight);
  this->host_.quiesced = true;
  this->step_(6100);
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  EXPECT_FALSE(this->host_.preflight);
  EXPECT_TRUE(this->host_.standby);

  // Services that do not stop in time: busy
  this->receive_(6200, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->sent_();
  this->host_.quiesced = false;
  this->receive_(7000, {0x00, 0x38, {0x00}});
  EXPECT_TRUE(this->sent_().empty());
  this->step_(8799);
  EXPECT_TRUE(this->sent_().empty());
  this->step_(8800);
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  EXPECT_FALSE(this->host_.preflight);
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerSleep, VersionZeroUnexpectedWakeReadsTheStateAgain) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
  this->tuya_.low_power_standby_cancelled();
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());
  this->sent_();
  // A timer or another source woke the module: no CMD12/00, no sleep until the full status is in again
  this->tuya_.low_power_standby_resumed(false, true);
  EXPECT_TRUE(this->sent_().empty());
  this->host_.standby = false;
  this->receive_(12000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  EXPECT_EQ(this->network_interval_(12100), (Frames{{0x02, 0x04}}));
  this->receive_(12200, {0x00, 0x02, {}});
  this->receive_(12300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
  EXPECT_EQ(this->sent_(), (Frames{{0x05, 0x00, 0x01}}));
  this->step_(12800);
  this->receive_(18000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroSleepsBetweenTheSlowProductQueries) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(1000);
  EXPECT_EQ(this->sent_(), (Frames{{0x09, 0x01, 0x01, 0x00, 0x01, 0x00}}));
  // No ACK: five quick product queries keep the module awake, the sixth starts the slow ones
  this->step_(2500);
  for (uint32_t now = 3000; now <= 5500; now += 500) {
    this->step_(now);
    EXPECT_EQ(this->sent_(), (Frames{{0x01}}));
    EXPECT_FALSE(this->host_.standby);
  }
  EXPECT_FALSE(this->host_.synchronized);
  // After 2 s without a byte the module sleeps until a timer or the MCU's wake line wakes it
  this->step_(7499);
  EXPECT_FALSE(this->host_.standby);
  this->step_(7500);
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->host_.synchronized);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());
  EXPECT_TRUE(this->sent_().empty());  // No CMD12/01: the MCU gave no consent

  // The MCU speaks on its own: the module stays awake and asks again
  this->receive_(8000, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  EXPECT_FALSE(this->host_.standby);
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
  EXPECT_EQ(this->sent_(), (Frames{{0x05, 0x00, 0x01}, {0x01}}));
  this->step_(8500);
  EXPECT_EQ(this->sent_(), (Frames{{0x01}}));
  this->step_(10500);
  EXPECT_TRUE(this->host_.standby);

  // A declined standby attempt: the next request waits for a new listening time
  this->tuya_.low_power_standby_cancelled();
  EXPECT_FALSE(this->host_.standby);
  this->step_(12499);
  EXPECT_FALSE(this->host_.standby);
  this->step_(12500);
  EXPECT_TRUE(this->host_.standby);

  // The MCU's wake line, long before the next slow query is due: the module asks at once and listens again
  this->tuya_.low_power_standby_resumed(true, true);
  this->host_.standby = false;
  EXPECT_TRUE(this->sent_().empty());
  this->step_(13000);
  EXPECT_EQ(this->sent_(), (Frames{{0x01}}));
  this->step_(14999);
  EXPECT_FALSE(this->host_.standby);
  this->step_(15000);
  EXPECT_TRUE(this->host_.standby);

  // A timer wake: no CMD12/00, and the next query goes out at once
  this->tuya_.low_power_standby_resumed(false, false);
  this->host_.standby = false;
  EXPECT_TRUE(this->sent_().empty());
  this->step_(280000);
  EXPECT_EQ(this->sent_(), (Frames{{0x01}}));
  EXPECT_FALSE(this->host_.standby);

  // The MCU answers: the recovery goes on as usual and the module stays awake until the MCU is in sync
  this->receive_(280100, {0x00, 0x01, bytes(V0_SLEEP_PRODUCT)});
  this->step_(282200);
  EXPECT_FALSE(this->host_.standby);
  EXPECT_FALSE(this->host_.synchronized);
}

TEST_F(TuyaLowPowerSleep, VersionZeroWakesTheMcuForEachCommand) {
  FakePin pin;
  this->host_.wake_output = &pin;
  this->handshake_(0, V0_SLEEP_PRODUCT);
  // The wake line comes with the product info. The MCU may sleep right after its answer, so CMD02 needs a pulse
  EXPECT_TRUE(pin.level);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_EQ(this->wait_for_frames_(120), (Frames{{0x02, 0x04}}));
  EXPECT_FALSE(pin.level);
  EXPECT_EQ(pin.pulses, 1);
  // The MCU answered that pulse; a restart heartbeat right after it queues CMD02 again, which needs a new pulse
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x00, {0x00}});
  EXPECT_TRUE(pin.level);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_EQ(this->wait_for_frames_(310), (Frames{{0x02, 0x04}}));
  EXPECT_EQ(pin.pulses, 2);
}

TEST_F(TuyaLowPowerSleep, VersionThreeOfferRequestAndWake) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  // The module offers sleep after 5 s without a byte
  this->step_(5299);
  EXPECT_TRUE(this->sent_().empty());
  this->step_(5300);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  this->receive_(5400, {0x03, 0x91, {0x00, 0x01}});
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->host_.standby);
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());  // The answer is the whole handshake
  // Every wake ends the consent with 91 01 01
  this->tuya_.low_power_standby_resumed(true, false);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x01, 0x01}}));
  this->host_.standby = false;

  // The MCU's own request: busy within the wake guard, granted after it
  this->receive_(5500, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x02}}));
  this->receive_(10500, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x00}}));
  EXPECT_TRUE(this->host_.standby);
  // A report ends the consent, and the MCU is told
  this->receive_(10600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x01, 0x01}}));
  EXPECT_FALSE(this->host_.standby);

  // A declined offer, then one without an answer
  this->step_(15600);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  this->receive_(15700, {0x03, 0x91, {0x00, 0x00}});
  EXPECT_FALSE(this->host_.standby);
  this->step_(20700);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  this->step_(21700);
  this->step_(26699);
  EXPECT_TRUE(this->sent_().empty());
  this->step_(26700);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));

  // During an update the MCU's request is busy with the update flag
  this->host_.ota = true;
  this->receive_(26800, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x04}}));
}

TEST_F(TuyaLowPowerSleep, VersionThreeWakeNoticeFollowsAWakePulse) {
  FakePin pin;
  this->host_.wake_output = &pin;
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->step_(5300);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  this->receive_(5400, {0x03, 0x91, {0x00, 0x01}});
  const int pulses = pin.pulses;
  // The sleeping MCU listens only after a pulse on its wake line
  this->tuya_.low_power_standby_resumed(true, true);
  EXPECT_TRUE(pin.level);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_EQ(this->wait_for_frames_(5410), (Frames{{0x91, 0x01, 0x01}}));
  EXPECT_FALSE(pin.level);
  EXPECT_EQ(pin.pulses, pulses + 1);
}

TEST_F(TuyaLowPowerSleep, VersionThreeCommandFollowsTheWakeNotice) {
  FakePin pin;
  this->host_.wake_output = &pin;
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->step_(5300);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  this->receive_(5400, {0x03, 0x91, {0x00, 0x01}});
  const int pulses = pin.pulses;
  // The MCU answered just now, but sleeps: the write waits for the pulse and the wake notice
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(5410);
  EXPECT_TRUE(pin.level);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_FALSE(this->host_.standby);
  EXPECT_EQ(this->wait_for_frames_(5420, 2), (Frames{{0x91, 0x01, 0x01}, {0x06, 0x01, 0x01, 0x00, 0x01, 0x01}}));
  EXPECT_EQ(pin.pulses, pulses + 1);
}

TEST_F(TuyaLowPowerSleep, VersionThreeUnexpectedWakeReadsTheStateAgain) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->step_(5300);
  this->receive_(5400, {0x03, 0x91, {0x00, 0x01}});
  this->sent_();
  // A version-3 MCU has no boot heartbeat: it is told and its state is read again
  this->tuya_.low_power_standby_resumed(false, false);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x01, 0x01}}));
  this->host_.standby = false;
  this->step_(5500);
  EXPECT_EQ(this->sent_(), (Frames{{0x08}}));
  // A report alone does not end the recovery; the complete status does
  this->receive_(5600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->receive_(5700, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x02}}));
  this->step_(6200);
  this->receive_(10500, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x00}}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroLaterDeclineTellsTheMcu) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
  this->tuya_.low_power_standby_cancelled();
  this->sent_();
  // The platform declines again after the intended first decline: the MCU learns that the module stays awake
  this->tuya_.low_power_standby_cancelled();
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}}));
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerSleep, VersionThreeConsentWhileBlockedWakesTheMcu) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->step_(5300);
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x00}}));
  // An update started after the offer: the MCU already sleeps, so it is told that the module stays awake
  this->host_.ota = true;
  this->receive_(5400, {0x03, 0x91, {0x00, 0x01}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x01, 0x01}}));
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerSleep, FlushFailureBlocksSleep) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->uart_.flush_result = uart::UARTFlushResult::UART_FLUSH_RESULT_TIMEOUT;
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}}));
  EXPECT_FALSE(this->host_.standby);  // The grant may not have left the UART
  this->uart_.flush_result = uart::UARTFlushResult::UART_FLUSH_RESULT_SUCCESS;
  this->receive_(12000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
}

TEST_F(TuyaLowPowerSleep, UartRxErrorResynchronizesAndBlocksSleep) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->host_.rx_errors = 1;
  this->step_(1000);
  EXPECT_TRUE(this->sent_().empty());
  // The state is not trusted any more: a sleep request is answered with busy, and as the MCU is awake the
  // product info is asked for again at once
  this->receive_(1100, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}, {0x01}}));
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerFrames, VersionThreeRefreshAsksForTheStatus) {
  EXPECT_FALSE(this->tuya_.request_low_power_refresh());  // Not synchronized yet
  this->synchronize_v3_();
  EXPECT_STREQ(this->tuya_.low_power_mcu_version(), "1.0.0");
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
  this->step_(1400);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, VersionZeroRefreshSetsDatapoint106) {
  this->handshake_(0);
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
  this->step_(1400);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x09);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{106, 0x01, 0x00, 0x01, 0x01}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroRefreshIsNotRestored) {
  this->handshake_(0);
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {106, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  int published = 0;
  this->tuya_.register_listener(106, [&published](const TuyaDatapoint &) { published++; });
  published = 0;  // Registering publishes the known value
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
  this->step_(1400);
  this->receive_(1500, {0x00, 0x09, {}});
  this->receive_(1600, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  // DP106 is only a trigger the MCU never reports: no value is restored for it
  this->step_(1400 + TuyaLowPowerSession::REPORT_TIMEOUT_MS);
  this->step_(1500 + TuyaLowPowerSession::REPORT_TIMEOUT_MS);
  EXPECT_EQ(published, 0);
}

TEST_F(TuyaLowPowerSleep, VersionZeroSleepWindowOnRefusesSleep) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(5500, {0x00, 0x05, {101, 0x01, 0x00, 0x01, 0x01}});
  this->sent_();
  this->receive_(6500, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerSleep, VersionZeroChangedSleepWindowAsksForTheProductInfo) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(1000, {0x00, 0x05, {102, 0x00, 0x00, 0x04, 22, 0, 6, 0}});
  this->receive_(1100, {0x00, 0x05, {102, 0x00, 0x00, 0x04, 23, 0, 6, 0}});
  this->sent_();
  // Its sleep mode may have changed: no sleep until the MCU sent its product info again
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}, {0x01}}));
  EXPECT_FALSE(this->host_.standby);
}

TEST_F(TuyaLowPowerFrames, MalformedSleepWindowWriteIsRefused) {
  this->synchronize_v3_();
  this->tuya_.force_set_raw_datapoint_value(102, {22, 30});  // The HC32 would read four bytes
  this->step_(1400);
  EXPECT_TRUE(this->uart_.sent().empty());
}

TEST_F(TuyaLowPowerFrames, MalformedReportLeavesAnOverdueWriteToTheStatusQuery) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();

  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  // Once the write is overdue, a CMD07 with an unknown datapoint type arrives: it must not end the write's wait
  // without the status query that follows a write without a report
  this->receive_(1400 + 1500, {0x03, 0x07, {0x01, 0x07, 0x00, 0x01, 0x00}});
  this->step_(1400 + 1510);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, VersionThreeLateAnswerToAStatusPollKeepsPolling) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();

  // The status poll 60 s after the handshake's query; it is queued, then sent
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  // No answer within the ACK timeout; it comes much later
  this->step_(200 + 61600);
  this->receive_(200 + 65000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->uart_.sent();
  // It answered the poll, so the module keeps polling
  this->step_(200 + 65000 + 60000);
  this->step_(200 + 65000 + 60010);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, VersionThreeReportLongAfterAnUnansweredPollIsItsOwn) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  // The poll is never answered; much later the MCU reports a change on its own
  this->step_(200 + 61600);
  this->step_(200 + 61700);  // The loop runs on after the poll is given up on
  this->receive_(200 + 90000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->uart_.sent();
  // It pushes changes: the status polls stop
  this->step_(200 + 90000 + 60000);
  this->step_(200 + 90000 + 60010);
  EXPECT_TRUE(this->uart_.sent().empty());
}

TEST_F(TuyaLowPowerWakeFrames, WakePulseRunsTheLoopWithoutItsInterval) {
  // The pulse of setup() is over
  EXPECT_FALSE(HighFrequencyLoopRequester::is_high_frequency());
  EXPECT_FALSE(this->pin_.level);
  this->synchronize_asleep_v3_();
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(1400);
  EXPECT_TRUE(this->pin_.level);
  EXPECT_TRUE(HighFrequencyLoopRequester::is_high_frequency());
  this->finish_pulse_(1410);
  EXPECT_FALSE(this->pin_.level);
  EXPECT_FALSE(HighFrequencyLoopRequester::is_high_frequency());
}

TEST_F(TuyaLowPowerWakeFrames, WriteGoesOutBetweenTheReportsThatAnswerTheWakePulse) {
  this->synchronize_asleep_v3_();
  // The MCU sleeps; the write needs a wake pulse
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  EXPECT_TRUE(this->uart_.sent().empty());
  // The MCU reports on every wake, before the pulse is over
  this->receive_(1410, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  EXPECT_TRUE(this->uart_.sent().empty());
  // The write does not wait for these reports to end, after which the MCU would sleep again
  this->finish_pulse_(1420);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}));
}

TEST_F(TuyaLowPowerFrames, WriteBackToTheOldValueWhileTheFirstIsSentGoesOut) {
  this->synchronize_v3_();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}));
  // The stored value is still off, but the write that switches on has not been reported yet
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->receive_(1600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(1610);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroWriteBackToTheOldValueWhileTheFirstIsSentGoesOut) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  ASSERT_EQ(this->ready_count_, 1);
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x09);
  // Acknowledged but not reported yet: off is still the stored value
  this->receive_(1450, {0x00, 0x09, {}});
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  // A version-0 write ends once the reports after it have been quiet for 500 ms
  this->receive_(1600, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
  std::vector<uint8_t> writes;
  for (uint32_t now : {1610, 2110, 2120}) {
    this->step_(now);
    for (const auto &f : this->uart_.sent()) {
      if (f.command == 0x09)
        writes = f.payload;
    }
  }
  EXPECT_EQ(writes, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroWriteBackAfterAnUnreportedWriteGoesOut) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  // Acknowledged and quiet, but never reported: the stored value is still off
  this->receive_(1450, {0x00, 0x09, {}});
  this->step_(1960);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(1970);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroWriteTheMcuNeverReportsStopsWaiting) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  int published = 0;
  this->tuya_.register_listener(1, [&published](const TuyaDatapoint &) { published++; });
  published = 0;  // Registering publishes the known value
  this->receive_(1450, {0x00, 0x09, {}});
  // The write went out at once, at loop time 800
  this->step_(800 + 12000 - 10);
  EXPECT_EQ(published, 0);
  // The MCU rejected the write without a report: its entities get off back, and setting it again sends nothing
  this->step_(800 + 12000);
  EXPECT_EQ(published, 1);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(1400 + 12010);
  EXPECT_TRUE(this->uart_.sent().empty());
}

TEST_F(TuyaLowPowerFrames, VersionZeroUnreportedWriteOfAnMcuOutOfSyncWaitsForTheResync) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(800);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  int published = 0;
  this->tuya_.register_listener(1, [&published](const TuyaDatapoint &) { published++; });
  published = 0;  // Registering publishes the known value
  // The write went out at loop time 800. No ACK: the module is out of sync when its report time is over
  for (uint32_t now = 2000; now <= 800 + 12000; now += 1000)
    this->step_(now);
  EXPECT_EQ(published, 0);
  // The MCU is back, and its status has no report of the write: the entities go back to off
  this->uart_.sent();
  this->receive_(13000, {0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->step_(13010);
  this->receive_(13100, {0x00, 0x02, {}});
  this->receive_(13200, {0x00, 0x05, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(13700);
  this->step_(13710);
  EXPECT_EQ(published, 1);
}

TEST_F(TuyaLowPowerFrames, VersionZeroReportOfAnotherWriteKeepsAnUnreportedWriteWaiting) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->receive_(1450, {0x00, 0x09, {}});
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(1960);
  this->step_(1970);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload[0], 0x02);
  // Only the second write is reported: datapoint 1 still stores off, but its write still waits for a report
  this->receive_(2000, {0x00, 0x09, {}});
  this->receive_(2010, {0x00, 0x05, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}});
  this->step_(2520);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->step_(2530);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, VersionThreeWriteBackDuringTheFallbackStatusQueryGoesOut) {
  this->synchronize_v3_();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->step_(1400 + 1500);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  // The status query is on the wire; the write that switches on has not been reported yet
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->receive_(3000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(3010);
  this->step_(3510);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, StatusPollAfterAWriteDoesNotRepeatIt) {
  this->synchronize_v3_();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->receive_(1500, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(1510);
  this->uart_.sent();
  // The next status poll is on the wire; the value it is asked for is already the MCU's
  this->step_(1400 + 60000);
  this->step_(1400 + 60010);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->receive_(61500, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(62100);
  EXPECT_TRUE(this->uart_.sent().empty());
}

TEST_F(TuyaLowPowerFrames, QueuedWritesKeepForcedOnesAndTheirOrder) {
  this->synchronize_v3_();
  // Datapoint 2 is on the wire; the writes to datapoint 1 wait behind it
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->tuya_.set_boolean_datapoint_value(1, false);  // replaces the queued write
  this->tuya_.force_set_boolean_datapoint_value(1, true);
  this->tuya_.set_boolean_datapoint_value(1, false);  // stays behind the forced write
  this->step_(1400);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload[0], 0x02);
  std::vector<uint8_t> values;
  uint32_t now = 1500;
  for (uint8_t reported : {0x07, 0x00, 0x01, 0x00}) {
    if (reported == 0x07) {
      this->receive_(now, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}});
    } else {
      this->receive_(now, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, reported}});
    }
    this->step_(now + 10);
    now += 100;
    for (const auto &f : this->uart_.sent())
      values.push_back(f.payload.back());
  }
  EXPECT_EQ(values, (std::vector<uint8_t>{0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, VersionZeroQueuedWritesKeepForcedOnesAndTheirOrder) {
  this->handshake_(0);
  this->uart_.sent();
  this->receive_(200, {0x00, 0x02, {}});
  this->receive_(300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();
  ASSERT_EQ(this->ready_count_, 1);
  // Datapoint 2 is on the wire; the writes to datapoint 1 wait behind it
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->tuya_.force_set_boolean_datapoint_value(1, true);
  this->tuya_.set_boolean_datapoint_value(1, false);  // stays behind the forced write
  // Each write is acknowledged, then reported; it ends once the reports have been quiet for 500 ms
  std::vector<std::vector<uint8_t>> writes;
  uint32_t now = 1000;
  for (const std::vector<uint8_t> &report :
       {std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07},
        std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}, std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}}) {
    this->step_(now);
    for (const auto &f : this->uart_.sent()) {
      if (f.command == 0x09)
        writes.push_back(f.payload);
    }
    this->receive_(now + 50, {0x00, 0x09, {}});
    this->receive_(now + 100, {0x00, 0x05, report});
    now += 700;
  }
  this->step_(now);
  this->uart_.sent();
  ASSERT_EQ(writes.size(), 3u);
  EXPECT_EQ(writes[0][0], 0x02);
  EXPECT_EQ(writes[1], (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}));
  EXPECT_EQ(writes[2], (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, FullQueueRepublishesTheDatapoint) {
  this->synchronize_v3_();
  int published = 0;
  this->tuya_.register_listener(1, [&published](const TuyaDatapoint &) { published++; });
  published = 0;  // Registering publishes the known value
  // The first one is sent; forced writes are not merged, so 32 wait and fill the queue
  for (uint32_t value = 0; value < 33; value++)
    this->tuya_.force_set_integer_datapoint_value(2, value);
  // A write that does not fit is not sent: its entities get the MCU's value back
  this->tuya_.set_boolean_datapoint_value(1, true);
  App.scheduler.call(millis());
  EXPECT_EQ(published, 1);
}

TEST_F(TuyaLowPowerWakeFrames, ReportsAnsweringAWakePulseKeepTheStatusPolls) {
  this->synchronize_asleep_v3_();
  // Long after the last poll, a write wakes the MCU; it reports before the pulse is over
  this->step_(10000);
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->receive_(10010, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->finish_pulse_(10020);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->receive_(10100, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(10110);
  this->uart_.sent();
  // These were answers, not reports the MCU sends on its own: the status poll still runs
  this->step_(10020 + 60000);
  this->finish_pulse_(10020 + 60010);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerAutoBaudFrames, ProductInfoLocksTheRate) {
  // setup() sends nothing; the scan probes at the configured rate first, then at the other one
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(10, 9600);
  this->step_(509);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(510, 115200);

  // The product info locks 115200 and the version-3 handshake goes on at that rate
  this->receive_(600, {0x03, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->step_(610);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  this->step_(1500);
  EXPECT_TRUE(this->uart_.sent().empty());
  EXPECT_EQ(this->uart_.get_baud_rate(), 115200u);
}

TEST_F(TuyaLowPowerAutoBaudFrames, RejectedProductInfoKeepsScanning) {
  this->expect_probe_(10, 9600);
  // The product parser rejects it: no lock and no product retry, the query goes out again at this rate
  this->receive_(100, {0x00, 0x01, bytes("{}")});
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(200, 9600);
  this->receive_(300, {0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->step_(310);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  EXPECT_EQ(this->uart_.get_baud_rate(), 9600u);
}

TEST_F(TuyaLowPowerAutoBaudFrames, AnswerReadAtTheTimeoutLocks) {
  this->expect_probe_(10, 9600);
  // Read in the pass in which the timeout ends, before the scan is polled: 9600 is kept
  this->receive_(510, {0x03, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  EXPECT_EQ(this->uart_.get_baud_rate(), 9600u);
}

TEST_F(TuyaLowPowerAutoBaudFrames, OldRateBytesAreDiscarded) {
  this->expect_probe_(10, 9600);
  // An answer at 9600 arrives after the read of the pass that changes the rate
  this->uart_.late = encode({0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->uart_.late_skip = 1;  // The loop first checks for a byte that ends a sleep handshake
  this->expect_probe_(510, 115200);
  EXPECT_TRUE(this->uart_.rx.empty());
  // It does not lock 115200: the scan goes back to 9600
  this->step_(520);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(1010, 9600);
}

TEST_F(TuyaLowPowerAutoBaudWakeFrames, ProbeTimeoutStartsAfterTheWakePulse) {
  const uint32_t sent_at = this->probe_after_pulse_(10, 9600);
  EXPECT_GT(sent_at, 10u);
  this->step_(sent_at + TuyaLowPowerAutoBaud::PROBE_TIMEOUT_MS - 1);
  EXPECT_FALSE(this->wake_pin_.level);
  EXPECT_EQ(this->uart_.get_baud_rate(), 9600u);
  this->probe_after_pulse_(sent_at + TuyaLowPowerAutoBaud::PROBE_TIMEOUT_MS, 115200);
}

TEST_F(TuyaLowPowerAutoBaudFrames, OtherFrameKeepsTheRate) {
  this->expect_probe_(10, 9600);
  // A report shows the rate is right; it is not handled, so it gets no ACK
  this->receive_(100, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x01}});
  EXPECT_TRUE(this->uart_.sent().empty());
  // Once the MCU has been quiet for 100 ms the product query goes out again at the same rate
  this->step_(199);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(200, 9600);
  // A silent MCU after that: the scan goes on at the other rate
  this->expect_probe_(700, 115200);
}

TEST_F(TuyaLowPowerAutoBaudFrames, SilentMcuSlowsTheScanAndWarnsOnce) {
  this->expect_probe_(10, 9600);
  // The module's own probe looped back from TX to RX does not keep the rate
  this->receive_(20, {0x00, 0x01, {}});
  uint32_t now = 510;
  uint32_t baud = 115200;
  for (uint32_t i = 1; i < TuyaLowPowerAutoBaud::FAST_PROBE_ATTEMPTS; ++i) {
    this->expect_probe_(now, baud);
    baud = baud == 9600 ? 115200 : 9600;
    now += TuyaLowPowerAutoBaud::PROBE_TIMEOUT_MS;
  }
  EXPECT_FALSE(this->tuya_.status_has_warning());
  this->expect_probe_(now, baud);
  EXPECT_TRUE(this->tuya_.status_has_warning());
  // From now on a probe every 2 s, at the same rate
  this->step_(now + TuyaLowPowerAutoBaud::SLOW_PROBE_TIMEOUT_MS - 1);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->expect_probe_(now + TuyaLowPowerAutoBaud::SLOW_PROBE_TIMEOUT_MS, baud);
}

TEST_F(TuyaLowPowerAutoBaudFrames, WritesWaitForTheRate) {
  this->tuya_.set_boolean_datapoint_value(1, true);
  // Only probes go out while the rate is not known
  uint32_t baud = 9600;
  for (uint32_t now = 10; now <= 2010; now += 500) {
    this->expect_probe_(now, baud);
    baud = baud == 9600 ? 115200 : 9600;
  }

  // The rate is found; the write goes out once the MCU's state is known
  this->receive_(2100, {0x00, 0x01, bytes(R"({"p":"abcdefgh","v":"1.0.0"})")});
  this->step_(2110);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);
  this->receive_(2200, {0x00, 0x02, {}});
  this->receive_(2300, {0x00, 0x05, {0x01, 0x01, 0x00, 0x01, 0x00}});
  EXPECT_EQ(this->uart_.sent().size(), 1u);  // its ACK
  this->step_(2800);
  this->step_(2810);
  EXPECT_EQ(this->ready_count_, 1);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x09);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}));
}

// A packet of the MCU update: command, offset, then the image bytes from that offset
std::vector<uint8_t> update_packet(uint8_t command, const std::vector<uint8_t> &image, uint32_t offset, size_t len) {
  std::vector<uint8_t> frame{command, static_cast<uint8_t>(offset >> 24), static_cast<uint8_t>(offset >> 16),
                             static_cast<uint8_t>(offset >> 8), static_cast<uint8_t>(offset)};
  frame.insert(frame.end(), image.begin() + offset, image.begin() + offset + len);
  return frame;
}

std::vector<uint8_t> update_image(size_t size) {
  std::vector<uint8_t> image(size);
  for (size_t i = 0; i < size; i++)
    image[i] = static_cast<uint8_t>(i * 7);
  return image;
}

TEST_F(TuyaLowPowerSleep, VersionZeroMcuUpdateSendsTheImage) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  const auto image = update_image(300);
  EXPECT_FALSE(this->tuya_.low_power_update_mcu(nullptr, 0));
  ASSERT_TRUE(this->tuya_.low_power_update_mcu(image.data(), image.size()));
  EXPECT_FALSE(this->tuya_.low_power_update_mcu(image.data(), image.size()));
  this->step_(6000);
  EXPECT_EQ(this->sent_(), (Frames{{0x0D, 0x00, 0x00, 0x01, 0x2C}}));
  // 256-byte packets after the erase, which has no answer
  this->receive_(6100, {0x00, 0x0D, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x0C, 0x00}}));
  this->step_(7099);
  EXPECT_TRUE(this->sent_().empty());
  this->step_(7100);
  EXPECT_EQ(this->sent_(), (Frames{update_packet(0x0E, image, 0, 256)}));

  // Writes, sleep requests and network states wait for the update
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->receive_(7200, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x03}}));
  EXPECT_FALSE(this->tuya_.request_low_power_refresh());

  this->receive_(7300, {0x00, 0x0E, {}});
  EXPECT_EQ(this->sent_(), (Frames{update_packet(0x0E, image, 256, 44)}));
  this->receive_(7400, {0x00, 0x0E, {}});
  EXPECT_EQ(this->sent_(), (Frames{update_packet(0x0E, image, 300, 0)}));
  // An answer to the end packet: the MCU's sum check failed, and it keeps its firmware
  this->receive_(7500, {0x00, 0x0E, {}});
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
}

TEST_F(TuyaLowPowerSleep, McuUpdateGivesUpOnAnUnacknowledgedPacket) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  const auto image = update_image(1500);
  ASSERT_TRUE(this->tuya_.low_power_update_mcu(image.data(), image.size()));
  this->step_(1000);
  EXPECT_EQ(this->sent_(), (Frames{{0x0A, 0x00, 0x00, 0x05, 0xDC}}));
  // Version 3 erases with the start; 1024-byte packets
  this->receive_(1100, {0x03, 0x0A, {0x02}});
  this->step_(1150);
  EXPECT_EQ(this->sent_(), (Frames{update_packet(0x0B, image, 0, 1024)}));
  for (uint32_t t = 3200; t <= 7400; t += 2100) {
    this->step_(t);
    this->step_(t + 50);
    EXPECT_EQ(this->sent_(), (Frames{update_packet(0x0B, image, 0, 1024)}));
  }
  this->step_(9500);
  EXPECT_TRUE(this->sent_().empty());
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
}

TEST_F(TuyaLowPowerSleep, McuUpdateWithoutAnAnswerToTheStart) {
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  const auto image = update_image(10);
  ASSERT_TRUE(this->tuya_.low_power_update_mcu(image.data(), image.size()));
  this->step_(1000);
  EXPECT_EQ(this->sent_(), (Frames{{0x0D, 0x00, 0x00, 0x00, 0x0A}}));
  this->step_(4001);
  EXPECT_TRUE(this->tuya_.request_low_power_refresh());
}

TEST_F(TuyaLowPowerFrames, ForcedWriteIsNotReplacedByANewerOne) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();
  // A write to DP2 is in flight, so the DP1 writes wait in the queue
  this->tuya_.set_integer_datapoint_value(2, 9);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->tuya_.force_set_boolean_datapoint_value(1, true);
  this->tuya_.set_boolean_datapoint_value(1, false);
  std::vector<uint8_t> values;
  uint32_t now = 1500;
  for (const std::vector<uint8_t> &report :
       {std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x09},
        std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x01}, std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}}) {
    this->receive_(now, {0x03, 0x07, report});
    this->step_(now + 10);
    now += 100;
    for (const auto &f : this->uart_.sent())
      values.push_back(f.payload.back());
  }
  EXPECT_EQ(values, (std::vector<uint8_t>{0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, RequestBackToTheOldValueWhileAWriteIsSentGoesOut) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);
  this->uart_.sent();
  this->tuya_.set_boolean_datapoint_value(1, true);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  // Off is the last reported value, but "on" is on the wire
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->receive_(1500, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x01}});
  this->step_(1510);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerFrames, RequestBackToTheReportedValueReplacesAQueuedWrite) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(800);  // The status is complete once its frames have been quiet for 500 ms
  this->uart_.sent();

  // A write to DP2 is in flight, so the DP1 write waits in the queue
  this->tuya_.set_integer_datapoint_value(2, 9);
  this->step_(1400);
  ASSERT_EQ(this->uart_.sent().size(), 1u);
  this->tuya_.set_boolean_datapoint_value(1, true);
  // Back to the reported value (off) before the queued write went out: it replaces the queued "on"
  this->tuya_.set_boolean_datapoint_value(1, false);
  this->receive_(1500, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x09}});
  this->step_(1510);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x01, 0x01, 0x00, 0x01, 0x00}));
}

TEST_F(TuyaLowPowerSleep, VersionZeroWakeWithTheNetworkKeptSendsNoNetworkState) {
  this->host_.keeps_network = true;
  this->sync_version_zero_(V0_SLEEP_PRODUCT);
  this->receive_(6000, {0x00, 0x38, {0x00}});
  // With the network kept, CMD12/01 follows the consent at once, and the first standby attempt goes ahead
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x00}, {0x12, 0x01}}));
  EXPECT_TRUE(this->tuya_.low_power_prepare_for_standby());
  this->tuya_.low_power_standby_resumed(true, true);
  EXPECT_EQ(this->sent_(), (Frames{{0x12, 0x00}}));
  this->host_.standby = false;
  EXPECT_TRUE(this->network_interval_(6100).empty());
}

TEST_F(TuyaLowPowerSleep, VersionZeroUnsynchronizedMcuIsNotGranted) {
  this->handshake_(0, V0_SLEEP_PRODUCT);
  this->sent_();
  this->receive_(6000, {0x00, 0x38, {0x00}});
  EXPECT_EQ(this->sent_(), (Frames{{0x38, 0x00, 0x01}}));
  EXPECT_FALSE(this->host_.standby);
  EXPECT_FALSE(this->tuya_.low_power_prepare_for_standby());
}

TEST_F(TuyaLowPowerSleep, AssumedFlushCountsAsSent) {
  this->sync_version_three_(V3_SLEEP_PRODUCT);
  this->uart_.flush_result = uart::UARTFlushResult::UART_FLUSH_RESULT_ASSUMED_SUCCESS;
  this->receive_(6000, {0x03, 0x91, {0x02}});
  EXPECT_EQ(this->sent_(), (Frames{{0x91, 0x02, 0x00}}));
  EXPECT_TRUE(this->host_.standby);
}

TEST_F(TuyaLowPowerFrames, VersionThreeWriteWaitsForTheWholeStatusPoll) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
  this->tuya_.set_integer_datapoint_value(2, 7);
  // The poll is answered in two frames: the write waits until they have been quiet for 500 ms
  this->receive_(60300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->step_(60400);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->receive_(60500, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(60990);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->step_(61000);
  this->step_(61010);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
}

TEST_F(TuyaLowPowerFrames, DisconnectedUartSetsAWarning) {
  this->synchronize_v3_();
  EXPECT_FALSE(this->tuya_.status_has_warning());
  this->uart_.connected = false;
  this->step_(1000);
  EXPECT_TRUE(this->tuya_.status_has_warning());
}

TEST_F(TuyaLowPowerFrames, ProductInfoWithoutJsonStartsTheHandshake) {
  this->uart_.sent();
  // Older MCU firmware sends the product ID and the version without JSON
  this->receive_(100, {0x00, 0x01, bytes("p1fiefpamvaqek4u1.0.0")});
  this->step_(110);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x02);  // The network state, not another product query
}

TEST_F(TuyaLowPowerFrames, DisconnectedUartAfterAMalformedProductInfoSetsAWarning) {
  this->uart_.sent();
  this->receive_(100, {0x03, 0x01, bytes("{}")});
  EXPECT_FALSE(this->tuya_.status_has_warning());
  this->uart_.connected = false;
  this->step_(200);
  EXPECT_TRUE(this->tuya_.status_has_warning());
}

TEST_F(TuyaLowPowerFrames, UnansweredPollDoesNotHoldWritesBack) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD08
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(60300);
  this->step_(61700);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->step_(61800);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
}

// The write goes out after the unanswered poll was given up on, then the poll's late full status arrives
class TuyaLowPowerLatePoll : public TuyaLowPowerFrames {
 protected:
  void write_after_abandoned_poll_() {
    this->synchronize_v3_();
    this->step_(200 + 60000);
    this->step_(200 + 60010);
    ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD08
    this->tuya_.set_integer_datapoint_value(2, 7);
    this->step_(60300);
    this->step_(61700);
    this->step_(61800);
    auto sent = this->uart_.sent();
    ASSERT_EQ(sent.size(), 1u);
    ASSERT_EQ(sent[0].command, 0x06);
    // Datapoint 2 still holds 5: the status from before the write
    this->receive_(62000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  }
};

TEST_F(TuyaLowPowerLatePoll, LateAnswerToAnAbandonedPollDoesNotConfirmAWrite) {
  this->write_after_abandoned_poll_();
  this->step_(63200);
  EXPECT_TRUE(this->uart_.sent().empty());
  // The write is not taken as confirmed: once it is overdue the module asks for the status
  this->step_(63400);
  this->step_(63500);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerLatePoll, LateStatusInSeveralFramesDoesNotConfirmAWrite) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  this->uart_.sent();
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(60300);
  this->step_(61700);
  this->step_(61800);
  ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD06
  // The poll's late status in two frames: the second one holds datapoint 2 with its old value
  this->receive_(62000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->receive_(62050, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(63400);
  this->step_(63500);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerLatePoll, WriteBetweenFramesOfTheLateStatusWaitsUntilItIsQuiet) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD08
  this->step_(61700);
  this->step_(61800);
  // The abandoned poll's late status in two frames; the write is made after the first one
  this->receive_(62000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(62010);
  EXPECT_TRUE(this->uart_.sent().empty());
  // The second frame still holds datapoint 2 with its old value; it does not settle the write
  this->receive_(62050, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(62400);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->step_(62520);  // Quiet counts from the second frame
  EXPECT_TRUE(this->uart_.sent().empty());
  // Once the series is quiet, the write goes out and waits for its own report
  this->step_(62560);
  this->step_(62570);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}));
}

TEST_F(TuyaLowPowerLatePoll, LateAnswerWhenTheWriteIsOverdueStillAsksForTheStatus) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  this->uart_.sent();
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(60300);
  this->step_(61700);
  this->step_(61800);
  ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD06
  // The late status arrives in the first loop pass after the write's timeout
  this->receive_(63400, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(63500);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerLatePoll, WriteBackAfterTheLatePollAnswerGoesOut) {
  this->write_after_abandoned_poll_();
  // Back to the value the late answer reported, while the first write still waits
  this->tuya_.set_integer_datapoint_value(2, 5);
  this->step_(62100);
  EXPECT_TRUE(this->uart_.sent().empty());
  this->step_(63400);
  this->step_(63500);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent[0].command, 0x08);
  // The MCU took the first write; once its status is quiet, the write back goes out
  this->receive_(63600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}});
  this->step_(64200);
  this->step_(64300);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}));
}

TEST_F(TuyaLowPowerLatePoll, WriteBackFromAListenerOfTheLatePollAnswerGoesOut) {
  // One captured reference, so the listener fits the callback without a heap allocation
  struct {
    TuyaLowPowerUART *tuya;
    bool armed;
    bool written_back;
  } state{&this->tuya_, false, false};
  this->tuya_.register_listener(2, [&state](const TuyaDatapoint &datapoint) {
    // An automation puts the value back as soon as the late answer reports the old one
    if (state.armed && datapoint.value_int == 5 && !std::exchange(state.written_back, true))
      state.tuya->set_integer_datapoint_value(2, 5);
  });
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  this->uart_.sent();
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(60300);
  this->step_(61700);
  this->step_(61800);
  ASSERT_EQ(this->uart_.sent().size(), 1u);  // CMD06
  state.armed = true;
  this->receive_(62000, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  ASSERT_TRUE(state.written_back);
  this->step_(63400);
  this->step_(63500);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent[0].command, 0x08);
  this->receive_(63600, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x07}});
  this->step_(64200);
  this->step_(64300);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}));
}

TEST_F(TuyaLowPowerFrames, StatusIsNotCompleteWhileAReportIsReceived) {
  this->handshake_(3);
  this->uart_.sent();
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00}});
  // The next report starts before the status is quiet for 500 ms and ends after that
  const auto raw = encode({0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->uart_.rx.insert(this->uart_.rx.end(), raw.begin(), raw.begin() + 4);
  this->step_(790);
  this->step_(810);
  EXPECT_EQ(this->ready_count_, 0);
  this->uart_.rx.insert(this->uart_.rx.end(), raw.begin() + 4, raw.end());
  this->step_(820);
  this->step_(1319);
  EXPECT_EQ(this->ready_count_, 0);
  this->step_(1320);
  EXPECT_EQ(this->ready_count_, 1);
}

TEST_F(TuyaLowPowerFrames, VersionThreeWritesDoNotHoldBackTheStatusPoll) {
  this->synchronize_v3_();
  // A write every 30 s: its replies do not count as the full status
  for (uint32_t at : {30000u, 50000u}) {
    this->step_(at);
    this->tuya_.set_boolean_datapoint_value(1, at == 30000u);
    this->step_(at + 10);
    ASSERT_EQ(this->uart_.sent().size(), 1u);
    this->receive_(at + 100, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, static_cast<uint8_t>(at == 30000u)}});
    this->step_(at + 700);
    this->uart_.sent();
  }
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  const auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, VersionThreeRestartSetsUpTheChildrenAgain) {
  int initialized = 0;
  this->tuya_.add_on_initialized_callback([&initialized]() { initialized++; });
  this->synchronize_v3_();
  EXPECT_EQ(initialized, 1);
  this->restart_v3_();
  EXPECT_EQ(initialized, 2);
  EXPECT_EQ(this->ready_count_, 1);  // on_mcu_ready runs once after boot
}

TEST_F(TuyaLowPowerFrames, ChildrenRestoreTheirValuesBeforeTheRestartReportsOverwriteThem) {
  std::vector<int> reported_at_setup;
  int reported = 0;
  this->tuya_.register_listener(2, [&reported](const TuyaDatapoint &) { reported++; });
  // Like a child entity that saves each reported value and writes its saved value back once set up
  this->tuya_.add_on_initialized_callback([this, &reported, &reported_at_setup]() {
    reported_at_setup.push_back(reported);
    this->tuya_.set_integer_datapoint_value(2, 9);
  });
  // At boot once the MCU's state is known: the reports have told the children their datapoint types
  this->handshake_(3);
  this->receive_(200, {0x03, 0x02, {}});
  this->receive_(300, {0x03, 0x07, {0x01, 0x01, 0x00, 0x01, 0x00, 0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  EXPECT_TRUE(reported_at_setup.empty());
  this->uart_.sent();
  this->step_(800);
  this->step_(900);
  EXPECT_EQ(reported_at_setup, (std::vector<int>{1}));
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x06);
  EXPECT_EQ(sent[0].payload, (std::vector<uint8_t>{0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x09}));
  this->receive_(950, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x09}});
  // After an MCU restart before its first report, which would overwrite the saved value
  this->restart_v3_();
  EXPECT_EQ(reported_at_setup, (std::vector<int>{1, 2}));
}

TEST_F(TuyaLowPowerFrames, RepeatedRestartQueuesOneRestartNotice) {
  this->synchronize_v3_();
  this->receive_(1000, {0x03, 0x00, {0x00}});
  this->receive_(1005, {0x03, 0x00, {0x00}});
  // The MCU answers every query, so nothing is dropped by a timeout
  size_t notices = 0;
  std::vector<Frame> replies;
  for (uint32_t now = 1010; now <= 4000; now += 50) {
    this->step_(now);
    for (const auto &reply : std::exchange(replies, {}))
      this->receive_(now + 10, reply);
    for (const auto &frame : this->uart_.sent()) {
      notices += frame.command == 0x13;
      if (frame.command == 0x02)
        replies.push_back({0x03, 0x02, {}});
      if (frame.command == 0x08)
        replies.push_back({0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
    }
  }
  EXPECT_EQ(notices, 1u);
}

TEST_F(TuyaLowPowerFrames, RestartDuringAWriteStartsWithTheWorkingModeQuery) {
  this->synchronize_v3_();
  this->tuya_.set_integer_datapoint_value(2, 7);
  this->step_(1000);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent[0].command, 0x06);
  // The MCU restarts before it reports the write; the write is given up on
  this->receive_(1100, {0x03, 0x00, {0x00}});
  this->step_(2600);
  this->step_(2700);
  sent = this->uart_.sent();
  ASSERT_FALSE(sent.empty());
  EXPECT_EQ(sent[0].command, 0x02);
}

TEST_F(TuyaLowPowerFrames, LongStatusSeriesDoesNotStopThePolling) {
  this->synchronize_v3_();
  this->step_(200 + 60000);
  this->step_(200 + 60010);
  auto sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  ASSERT_EQ(sent[0].command, 0x08);
  // The answer to the poll comes as a series of frames that lasts longer than 3 s
  for (uint32_t now = 60300; now <= 64000; now += 400)
    this->receive_(now, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  this->step_(64600);
  this->uart_.sent();
  this->step_(200 + 120000);
  this->step_(200 + 120010);
  sent = this->uart_.sent();
  ASSERT_EQ(sent.size(), 1u);
  EXPECT_EQ(sent[0].command, 0x08);
}

TEST_F(TuyaLowPowerFrames, WriteDroppedOutOfSyncIsRestoredAfterTheResync) {
  this->synchronize_v3_();
  int published = 0;
  this->tuya_.register_listener(1, [&published](const TuyaDatapoint &) { published++; });
  published = 0;  // Registering publishes the known value
  this->receive_(1000, {0x03, 0x00, {0x00}});
  this->step_(1010);
  // Out of sync, nothing is sent: 32 forced writes fill the queue and the next one is dropped
  for (uint32_t value = 0; value < 32; value++)
    this->tuya_.force_set_integer_datapoint_value(2, value);
  this->tuya_.set_boolean_datapoint_value(1, true);
  App.scheduler.call(millis());
  EXPECT_EQ(published, 0);
  this->uart_.sent();
  this->receive_(1100, {0x03, 0x02, {}});
  this->receive_(1200, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05}});
  // The status has no report of datapoint 1; its entities go back to the MCU's value once the writes are done
  uint32_t now = 1700;
  for (uint8_t value = 0; value < 32; value++, now += 600) {
    this->step_(now);
    this->receive_(now + 50, {0x03, 0x07, {0x02, 0x02, 0x00, 0x04, 0x00, 0x00, 0x00, value}});
  }
  EXPECT_EQ(published, 0);
  this->step_(now + TuyaLowPowerSession::REPORT_TIMEOUT_MS);
  EXPECT_EQ(published, 1);
}

}  // namespace esphome::tuya::testing

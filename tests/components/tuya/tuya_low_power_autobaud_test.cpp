#include <gtest/gtest.h>
#include <cstdint>
#include <string>
#include "esphome/components/tuya/tuya_low_power_autobaud.h"

namespace esphome::tuya::testing {

using AutoBaud = TuyaLowPowerAutoBaud;

static const std::string PRODUCT = R"({"p":"x"})";

static bool receive(AutoBaud &scan, uint8_t command, const std::string &payload, uint32_t now) {
  return scan.frame_received(command, reinterpret_cast<const uint8_t *>(payload.data()), payload.size(), now);
}

// Sends the probe that is due at now, at the expected rate
static void probe(AutoBaud &scan, uint32_t now, uint32_t baud) {
  ASSERT_TRUE(scan.probe_due(now, false));
  EXPECT_EQ(scan.baud(), baud);
  scan.probe_sent(now);
}

TEST(TuyaLowPowerAutoBaud, OffUntilEnabled) {
  AutoBaud scan;
  EXPECT_FALSE(scan.searching());
  EXPECT_FALSE(scan.locked());
  EXPECT_FALSE(scan.enabled());
  scan.enable();
  EXPECT_TRUE(scan.enabled());
  // Nothing goes out before start()
  EXPECT_FALSE(scan.searching());
  EXPECT_FALSE(scan.probe_due(0, false));
  scan.start(9600);
  EXPECT_TRUE(scan.searching());
}

TEST(TuyaLowPowerAutoBaud, TimeoutSwitchesRate) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 1000, 9600);
  EXPECT_FALSE(scan.probe_due(1499, false));
  probe(scan, 1500, 115200);
}

TEST(TuyaLowPowerAutoBaud, StartsAtTheConfiguredRate) {
  AutoBaud scan;
  scan.start(115200);
  probe(scan, 0, 115200);
  scan.start(57600);  // Neither rate: the scan starts at 9600
  probe(scan, 0, 9600);
}

TEST(TuyaLowPowerAutoBaud, LocksOnlyOnProductInfo) {
  AutoBaud scan;
  scan.start(115200);
  // Frames before the first probe count for nothing
  EXPECT_FALSE(receive(scan, 0x01, PRODUCT, 0));
  probe(scan, 0, 115200);
  EXPECT_FALSE(receive(scan, 0x05, "x", 50));
  EXPECT_FALSE(receive(scan, 0x01, "{", 55));     // Too short for JSON
  EXPECT_FALSE(receive(scan, 0x01, "x}", 60));    // Not JSON
  EXPECT_TRUE(receive(scan, 0x01, PRODUCT, 70));  // In the same read as the frames before it
  EXPECT_TRUE(scan.locked());
  EXPECT_FALSE(scan.searching());
  EXPECT_EQ(scan.baud(), 115200u);
  // After the lock nothing changes
  EXPECT_FALSE(receive(scan, 0x05, "x", 500));
  EXPECT_FALSE(scan.probe_due(1000, false));
}

TEST(TuyaLowPowerAutoBaud, LateProductInfoStillLocks) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  // The loop reads frames before it polls the scan, so the UART is still at 9600
  EXPECT_TRUE(receive(scan, 0x01, "{}", 600));
  EXPECT_EQ(scan.baud(), 9600u);
}

TEST(TuyaLowPowerAutoBaud, EchoedProbeProvesNothing) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  // TX looped back to RX: the module's own empty CMD01
  EXPECT_FALSE(receive(scan, 0x01, "", 20));
  EXPECT_FALSE(scan.probe_due(499, false));
  probe(scan, 500, 115200);
}

TEST(TuyaLowPowerAutoBaud, OtherFrameKeepsRateAndProbesAgain) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  probe(scan, 500, 115200);  // No reply at 9600.

  // The MCU wakes up and reports on its own: wait for a pause, then probe again at the same rate.
  EXPECT_FALSE(receive(scan, 0x05, "x", 800));
  EXPECT_FALSE(scan.probe_due(899, false));
  probe(scan, 900, 115200);
  EXPECT_TRUE(receive(scan, 0x01, PRODUCT, 950));
  EXPECT_EQ(scan.baud(), 115200u);
}

TEST(TuyaLowPowerAutoBaud, BurstRightAfterProbeKeepsRate) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  // The MCU ignores the probe and reports from 30 to 200 ms.
  for (uint32_t t = 30; t <= 200; t += 20) {
    receive(scan, 0x05, "x", t);
    EXPECT_FALSE(scan.probe_due(t, false));
  }
  // After the burst the probe goes out again at 9600, never switching to 115200.
  probe(scan, 290, 9600);
  EXPECT_FALSE(scan.probe_due(789, false));
  probe(scan, 790, 115200);  // A silent MCU after that: the search goes on.
}

TEST(TuyaLowPowerAutoBaud, SteadyTrafficStillProbes) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  uint32_t t = 10;
  for (; t < AutoBaud::PROBE_TIMEOUT_MS; t += 50) {
    receive(scan, 0x05, "x", t);
    EXPECT_FALSE(scan.probe_due(t, false));
  }
  receive(scan, 0x05, "x", t);
  probe(scan, t, 9600);
}

TEST(TuyaLowPowerAutoBaud, RateChangeWaitsForAFrameComingIn) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  EXPECT_FALSE(scan.probe_due(500, true));
  EXPECT_FALSE(scan.probe_due(500 + AutoBaud::RX_GRACE_MS - 1, true));
  // A frame that never ends does not hold the scan for longer
  ASSERT_TRUE(scan.probe_due(500 + AutoBaud::RX_GRACE_MS, true));
  EXPECT_EQ(scan.baud(), 115200u);
}

TEST(TuyaLowPowerAutoBaud, SilentMcuIsProbedSlowlyAtOneRate) {
  AutoBaud scan;
  scan.start(9600);
  uint32_t now = 0;
  uint32_t baud = 9600;
  for (uint32_t i = 0; i < AutoBaud::FAST_PROBE_ATTEMPTS; ++i) {
    probe(scan, now, baud);
    baud = baud == 9600 ? 115200 : 9600;
    now += AutoBaud::PROBE_TIMEOUT_MS;
  }
  EXPECT_FALSE(scan.slow());
  probe(scan, now, baud);
  EXPECT_TRUE(scan.slow());
  // Each probe waits longer now, and the rate changes only after SLOW_RATE_PROBES of them
  EXPECT_FALSE(scan.probe_due(now + AutoBaud::SLOW_PROBE_TIMEOUT_MS - 1, false));
  for (uint32_t i = 1; i < AutoBaud::SLOW_RATE_PROBES; ++i) {
    now += AutoBaud::SLOW_PROBE_TIMEOUT_MS;
    probe(scan, now, baud);
  }
  now += AutoBaud::SLOW_PROBE_TIMEOUT_MS;
  probe(scan, now, baud == 9600 ? 115200 : 9600);
}

TEST(TuyaLowPowerAutoBaud, AwakeMcuRestoresFastPace) {
  AutoBaud scan;
  scan.start(9600);
  uint32_t now = 0;
  for (uint32_t i = 0; i <= AutoBaud::FAST_PROBE_ATTEMPTS; ++i) {
    ASSERT_TRUE(scan.probe_due(now, false));
    scan.probe_sent(now);
    now += AutoBaud::SLOW_PROBE_TIMEOUT_MS;
  }
  ASSERT_TRUE(scan.slow());
  receive(scan, 0x05, "x", now);
  EXPECT_FALSE(scan.slow());
  const uint32_t baud = scan.baud();
  probe(scan, now + AutoBaud::MIN_PROBE_GAP_MS, baud);
  // Back to the fast pace, which changes the rate at each timeout
  probe(scan, now + AutoBaud::MIN_PROBE_GAP_MS + AutoBaud::PROBE_TIMEOUT_MS, baud == 9600 ? 115200 : 9600);
}

}  // namespace esphome::tuya::testing

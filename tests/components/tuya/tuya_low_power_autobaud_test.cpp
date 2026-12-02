#include <gtest/gtest.h>
#include <cstdint>
#include <string>
#include "esphome/components/tuya/tuya_low_power_autobaud.h"

namespace esphome::tuya::testing {

using AutoBaud = TuyaLowPowerAutoBaud;

static const std::string PRODUCT = R"({"p":"abcdefgh","v":"1.0.0"})";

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

struct ProductCase {
  const char *name;
  uint8_t command;
  std::string payload;
  bool locks;
};

// Only a product info that the product parser accepts locks; any other frame keeps the rate and probes again
TEST(TuyaLowPowerAutoBaud, LocksOnlyOnProductInfo) {
  const ProductCase cases[] = {
      {"version 0", 0x01, R"({"p":"abcdefgh","v":"1.0.0","m":0})", true},
      {"version 3", 0x01, R"({"p":"kmzavs7l2zpvjcqr","v":"1.0.9","m":2,"mt":10,"n":0,"mwkpt":50})", true},
      {"empty JSON", 0x01, "{}", false},
      {"no version", 0x01, R"({"p":"abcdefgh"})", false},
      {"too short", 0x01, "{", false},
      {"not JSON", 0x01, "abcdefghijk}", false},
      {"PID too long", 0x01, R"({"p":")" + std::string(49, 'a') + R"(","v":"1.0.0"})", false},
      {"other command", 0x05, PRODUCT, false},
  };
  for (const auto &c : cases) {
    SCOPED_TRACE(c.name);
    AutoBaud scan;
    scan.start(115200);
    // Frames before the first probe count for nothing
    EXPECT_FALSE(receive(scan, 0x01, PRODUCT, 0));
    probe(scan, 0, 115200);
    EXPECT_EQ(receive(scan, c.command, c.payload, 50), c.locks);
    EXPECT_EQ(scan.locked(), c.locks);
    EXPECT_EQ(scan.searching(), !c.locks);
    if (c.locks) {
      // After the lock nothing changes
      EXPECT_FALSE(receive(scan, 0x05, "x", 500));
      EXPECT_FALSE(scan.probe_due(1000, false));
    } else {
      // The frame proves the rate: the query goes out again at 115200 once the MCU pauses, and can still lock
      EXPECT_FALSE(scan.probe_due(50 + AutoBaud::MIN_PROBE_GAP_MS - 1, false));
      probe(scan, 50 + AutoBaud::MIN_PROBE_GAP_MS, 115200);
      EXPECT_TRUE(receive(scan, 0x01, PRODUCT, 200));
    }
    EXPECT_EQ(scan.baud(), 115200u);
  }
}

TEST(TuyaLowPowerAutoBaud, ProductInfoAfterOtherFramesInOneReadLocks) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  EXPECT_FALSE(receive(scan, 0x05, "x", 50));
  EXPECT_FALSE(receive(scan, 0x01, "{}", 50));
  EXPECT_TRUE(receive(scan, 0x01, PRODUCT, 50));
}

TEST(TuyaLowPowerAutoBaud, LateProductInfoStillLocks) {
  AutoBaud scan;
  scan.start(9600);
  probe(scan, 0, 9600);
  // The loop reads frames before it polls the scan, so the UART is still at 9600
  EXPECT_TRUE(receive(scan, 0x01, PRODUCT, 600));
  EXPECT_EQ(scan.baud(), 9600u);
}

// The probe timeout, the RX grace and the pause before a new query each hold across the wrap of the millisecond
// counter (start values put a different one across it)
TEST(TuyaLowPowerAutoBaud, TimeoutsAcrossCounterWrap) {
  for (const uint32_t start : {UINT32_MAX - 100, UINT32_MAX - 600, UINT32_MAX - 850}) {
    SCOPED_TRACE(start);
    AutoBaud scan;
    scan.start(9600);
    probe(scan, start, 9600);
    EXPECT_FALSE(scan.probe_due(start + AutoBaud::PROBE_TIMEOUT_MS - 1, false));
    EXPECT_FALSE(scan.probe_due(start + AutoBaud::PROBE_TIMEOUT_MS + AutoBaud::RX_GRACE_MS - 1, true));
    const uint32_t next = start + AutoBaud::PROBE_TIMEOUT_MS + AutoBaud::RX_GRACE_MS;
    probe(scan, next, 115200);
    EXPECT_FALSE(receive(scan, 0x05, "x", next + 10));
    EXPECT_FALSE(scan.probe_due(next + 10 + AutoBaud::MIN_PROBE_GAP_MS - 1, false));
    probe(scan, next + 10 + AutoBaud::MIN_PROBE_GAP_MS, 115200);
  }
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

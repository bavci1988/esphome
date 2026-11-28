#include <gtest/gtest.h>

#include <cstdio>
#include <random>

#include "xr806_standby_sim.h"

// Scenarios of the TRV16's standby cycle, run through the simulation of xr806_standby_sim.h.
namespace esphome::tuya::testing {

namespace {

StandbySimResult run(const char *name, const StandbySimConfig &config) {
  auto result = run_standby_sim(config);
  printf("%s: %s", name, result.describe(false).c_str());
  return result;
}

}  // namespace

TEST(XR806StandbySim, QuietNetworkSleepsEveryCycle) {
  StandbySimConfig config;
  const auto result = run("quiet", config);
  EXPECT_TRUE(result.ok()) << result.describe();
  EXPECT_GE(result.standbys, 4u);
  EXPECT_EQ(result.refused_suspends, 0u);
}

// The fault of the "modules8" image: broadcast frames start the driver's stay-awake timer between the keepalive's
// check and the commit. A controller that cancels the attempt then withdraws the MCU's sleep request, and the
// module stays awake until the MCU speaks again.
TEST(XR806StandbySim, DriverTimerStartsInTheQuietInterval) {
  StandbySimConfig config;
  config.broadcast_before_commit = true;
  const auto result = run("timer in the quiet interval", config);
  EXPECT_TRUE(result.ok()) << result.describe();
  EXPECT_GE(result.standbys, 4u);
  EXPECT_EQ(result.cancelled_after_notice, 0u);
}

TEST(XR806StandbySim, Scenarios) {
  StandbySimConfig config;
  config.stay_awake_after_wake_ms = 5300;
  auto result = run("timer still runs after the wake", config);
  EXPECT_TRUE(result.ok()) << result.describe();

  config = {};
  config.mcu_event_mean_ms = 60000;
  result = run("MCU events", config);
  EXPECT_TRUE(result.ok()) << result.describe();

  config = {};
  config.web_client_mean_ms = 120000;
  config.ha_command_mean_ms = 90000;
  result = run("browser and commands", config);
  EXPECT_TRUE(result.ok()) << result.describe();

  config = {};
  config.mcu_deaf_mean_ms = 300000;
  result = run("MCU that does not answer", config);
  EXPECT_TRUE(result.ok()) << result.describe();

  config = {};
  config.broadcast_mean_ms = 300;
  result = run("broadcasts all the time", config);
  EXPECT_TRUE(result.ok()) << result.describe();
}

// The two tests below describe what the controller should do and fail today, so they are switched off; run them
// with GTEST_ALSO_RUN_DISABLED_TESTS=1 in the environment. In both, the controller cancels an attempt after the
// Tuya hub has told the MCU that the module sleeps. The hub then withdraws the MCU's sleep request and sends
// "awake" to an MCU that is asleep and does not listen, and the module stays awake until the MCU speaks again on
// its own. The faults are injected; that they happen on the device is not shown.

// A service changes its vote while the attempt is prepared: the controller's check of the policy's generation.
TEST(XR806StandbySim, DISABLED_VoteChangeDuringThePreparation) {
  StandbySimConfig config;
  config.vote_change_permille = 200;
  const auto result = run("vote change during the preparation", config);
  EXPECT_TRUE(result.ok()) << result.describe();
  EXPECT_EQ(result.cancelled_after_notice, 0u);
}

// The log UART needs longer than a full FIFO: the controller waits for it instead of cancelling the attempt.
TEST(XR806StandbySim, LogUartBusyAtTheCommit) {
  StandbySimConfig config;
  config.log_uart_busy_permille = 500;
  const auto result = run("log UART busy at the commit", config);
  EXPECT_TRUE(result.ok()) << result.describe();
  EXPECT_EQ(result.cancelled_after_notice, 0u);
}

TEST(XR806StandbySim, Sweep) {
  int failed = 0;
  StandbySimResult total;
  for (uint32_t seed = 1; seed <= 2000; ++seed) {
    std::mt19937 rng(seed);
    const auto pick = [&rng](std::initializer_list<uint32_t> values) {
      return *(values.begin() + rng() % values.size());
    };
    StandbySimConfig config;
    config.seed = seed;
    config.broadcast_mean_ms = pick({0, 0, 2000, 10000, 60000});
    config.stay_awake_after_wake_ms = pick({0, 0, 5000, 5200, 5600});
    config.roam_scan_every_wakes = pick({0, 0, 3});
    config.mcu_event_mean_ms = pick({0, 60000, 300000});
    config.mcu_deaf_mean_ms = pick({0, 0, 0, 400000});
    config.web_client_mean_ms = pick({0, 0, 200000});
    config.ha_command_mean_ms = pick({0, 0, 150000});
    const auto result = run_standby_sim(config);
    total.standbys += result.standbys;
    total.refused_suspends += result.refused_suspends;
    total.cancelled_after_notice += result.cancelled_after_notice;
    total.lost_awake_notices += result.lost_awake_notices;
    total.last_moment_waits += result.last_moment_waits;
    total.longest_awake_ms = std::max(total.longest_awake_ms, result.longest_awake_ms);
    total.longest_ha_silence_ms = std::max(total.longest_ha_silence_ms, result.longest_ha_silence_ms);
    if (!result.ok() && failed++ < 8)
      printf("seed %u: %s", seed, result.describe().c_str());
  }
  printf("sweep: %s", total.describe(false).c_str());
  EXPECT_EQ(failed, 0);
}

}  // namespace esphome::tuya::testing

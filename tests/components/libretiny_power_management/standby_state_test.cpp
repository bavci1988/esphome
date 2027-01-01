#include <gtest/gtest.h>
#include "esphome/components/libretiny_power_management/standby_state.h"

namespace esphome::libretiny_power_management::testing {

static constexpr uint32_t QUIET_MS = 250;
static constexpr uint32_t AWAKE_MS = 5000;

// Runs due() until the quiet interval has passed at `now`, with the generation kept constant.
static bool due_after_quiet(StandbyState &state, uint32_t now) {
  state.due(now, 1, true, true);
  return state.due(now + QUIET_MS, 1, true, true);
}

TEST(StandbyState, UnexpectedWakeDoublesAwakeHoldUpToMaximum) {
  StandbyState state;
  state.configure(QUIET_MS, AWAKE_MS);
  state.boot(0);
  EXPECT_EQ(state.awake_hold_ms(), AWAKE_MS);
  state.finished(0, false);
  EXPECT_EQ(state.awake_hold_ms(), 2 * AWAKE_MS);
  state.finished(0, false);
  EXPECT_EQ(state.awake_hold_ms(), 4 * AWAKE_MS);
  for (int i = 0; i < 20; ++i)
    state.finished(0, false);
  EXPECT_EQ(state.awake_hold_ms(), StandbyState::MAX_BACKOFF_MS);
  // Never disabled: an attempt is due again after the longest hold
  EXPECT_TRUE(due_after_quiet(state, StandbyState::MAX_BACKOFF_MS));
  state.finished(0, true);
  EXPECT_EQ(state.failures(), 0);
  EXPECT_EQ(state.awake_hold_ms(), AWAKE_MS);
}

TEST(StandbyState, NotEnteredIsNoFailure) {
  StandbyState state;
  state.configure(QUIET_MS, AWAKE_MS);
  state.boot(0);
  state.finished(0, false);
  state.not_entered(10000);
  EXPECT_EQ(state.failures(), 1);
  // A request is consumed and the awake hold starts again at the time of the attempt
  EXPECT_FALSE(due_after_quiet(state, 10000 + AWAKE_MS));
  EXPECT_TRUE(due_after_quiet(state, 10000 + 2 * AWAKE_MS));
}

TEST(StandbyState, DueNeedsRequestOwnersAndStableGeneration) {
  StandbyState state;
  state.configure(QUIET_MS, AWAKE_MS);
  state.boot(0);
  EXPECT_FALSE(state.due(AWAKE_MS, 1, false, true));
  EXPECT_FALSE(state.due(AWAKE_MS, 1, true, false));
  EXPECT_FALSE(state.due(AWAKE_MS, 1, true, true));             // starts the quiet interval
  EXPECT_FALSE(state.due(AWAKE_MS + QUIET_MS, 2, true, true));  // a vote changed: starts again
  EXPECT_TRUE(state.due(AWAKE_MS + 2 * QUIET_MS, 2, true, true));
}

TEST(StandbyState, RepeatedPmRefusalCountsAsOneFailure) {
  StandbyState state;
  state.configure(QUIET_MS, AWAKE_MS);
  state.boot(0);
  for (uint8_t i = 1; i < StandbyState::MAX_PM_REFUSALS; ++i)
    EXPECT_FALSE(state.pm_refused(0));
  EXPECT_EQ(state.failures(), 0);
  EXPECT_TRUE(state.pm_refused(0));
  EXPECT_EQ(state.failures(), 1);
  // The count starts again after a failure, and an expected wake clears it
  EXPECT_FALSE(state.pm_refused(0));
  state.finished(0, true);
  for (uint8_t i = 1; i < StandbyState::MAX_PM_REFUSALS; ++i)
    EXPECT_FALSE(state.pm_refused(0));
  EXPECT_EQ(state.failures(), 0);
}

TEST(StandbyState, AwakeHoldOver) {
  StandbyState state;
  state.configure(QUIET_MS, AWAKE_MS);
  state.boot(1000);
  EXPECT_FALSE(state.awake_hold_over(1000 + AWAKE_MS - 1));
  EXPECT_TRUE(state.awake_hold_over(1000 + AWAKE_MS));
  // An unexpected wake doubles the hold
  state.finished(2000, false);
  EXPECT_FALSE(state.awake_hold_over(2000 + AWAKE_MS));
  EXPECT_TRUE(state.awake_hold_over(2000 + 2 * AWAKE_MS));
}

struct ExpectedWakeCase {
  bool refused;
  uint32_t reason;
  bool has_wake_pin;
  bool wifi_wake;
  bool expected;
};

TEST(StandbyState, ExpectedWake) {
  const ExpectedWakeCase cases[] = {
      {false, StandbyState::WAKE_TIMER, false, false, true},
      {false, StandbyState::WAKE_PIN, true, false, true},
      {false, StandbyState::WAKE_PIN, false, false, false},
      {true, StandbyState::WAKE_PIN, true, false, true},
      {true, StandbyState::WAKE_PIN, false, false, false},
      {false, StandbyState::WAKE_WIFI, false, false, false},
      {false, StandbyState::WAKE_WIFI, false, true, true},
      {false, StandbyState::WAKE_TIMER | StandbyState::WAKE_OTHER, false, false, false},
      {false, StandbyState::WAKE_OTHER, false, true, false},
      {true, StandbyState::WAKE_TIMER, false, false, false},
      {true, StandbyState::WAKE_WIFI, false, true, true},
      {true, 0, false, true, false},
  };
  for (const auto &c : cases) {
    EXPECT_EQ(StandbyState::expected_wake(c.refused, c.reason, c.has_wake_pin, c.wifi_wake), c.expected)
        << "refused " << c.refused << " reason 0x" << std::hex << c.reason;
  }
}

}  // namespace esphome::libretiny_power_management::testing

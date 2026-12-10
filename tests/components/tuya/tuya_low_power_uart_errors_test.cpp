#include <gtest/gtest.h>
#include <cstdint>
#include "esphome/components/tuya/tuya_low_power_uart_errors.h"

namespace esphome::tuya::testing {

TEST(TuyaLowPowerUartErrors, IgnoresProbeErrorsButInvalidatesAfterLock) {
  TuyaLowPowerUartErrors guard;
  guard.reset(7);
  EXPECT_TRUE(guard.unchanged(7));
  EXPECT_FALSE(guard.observe(10, true));  // Wrong-baud framing errors.
  EXPECT_TRUE(guard.unchanged(10));
  EXPECT_FALSE(guard.observe(10, false));  // No new error on lock.
  EXPECT_TRUE(guard.observe(11, false));   // New post-lock loss is relevant.
  EXPECT_FALSE(guard.unchanged(12));       // Sleep veto before loop handles loss.
  EXPECT_FALSE(guard.observe(12, true));   // New probing epoch can ignore errors.
  EXPECT_TRUE(guard.unchanged(12));
}

}  // namespace esphome::tuya::testing

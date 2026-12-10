#include <gtest/gtest.h>

#include <cstdint>

#include "esphome/components/tuya/tuya_low_power_sleep_window.h"

namespace esphome::tuya::testing {

using Window = TuyaLowPowerSleepWindow;

TEST(TuyaLowPowerSleepWindow, RejectsValuesTheHc32ReadsUnchecked) {
  const uint8_t on[] = {1};
  const uint8_t two[] = {2};
  const uint8_t overnight[] = {22, 30, 6, 45};
  const uint8_t minute_60[] = {22, 60, 6, 45};
  const uint8_t hour_24[] = {24, 0, 6, 45};
  EXPECT_TRUE(Window::valid_datapoint(101, 1, on, 1));
  EXPECT_FALSE(Window::valid_datapoint(101, 1, two, 1));
  EXPECT_FALSE(Window::valid_datapoint(101, 0, on, 1));
  EXPECT_FALSE(Window::valid_datapoint(101, 1, on, 0));
  EXPECT_TRUE(Window::valid_datapoint(102, 0, overnight, 4));
  EXPECT_FALSE(Window::valid_datapoint(102, 0, overnight, 1));  // The HC32 reads four bytes anyway
  EXPECT_FALSE(Window::valid_datapoint(102, 0, overnight, 5));
  EXPECT_FALSE(Window::valid_datapoint(102, 1, overnight, 4));
  EXPECT_FALSE(Window::valid_datapoint(102, 0, minute_60, 4));
  EXPECT_FALSE(Window::valid_datapoint(102, 0, hour_24, 4));
  uint8_t schedule[32]{};
  for (size_t i = 0; i < 8; ++i) {
    schedule[4 * i] = static_cast<uint8_t>(6 + i);
    schedule[4 * i + 1] = static_cast<uint8_t>(i * 5);
    schedule[4 * i + 3] = 210;
  }
  EXPECT_TRUE(Window::valid_datapoint(107, 0, schedule, 32));
  EXPECT_FALSE(Window::valid_datapoint(107, 0, schedule, 31));
  EXPECT_FALSE(Window::valid_datapoint(107, 1, schedule, 32));
  schedule[9] = 60;
  EXPECT_FALSE(Window::valid_datapoint(107, 0, schedule, 32));
  EXPECT_TRUE(Window::valid_datapoint(2, 4, on, 1));  // Other datapoints are left to the report check
}

TEST(TuyaLowPowerSleepWindow, ChangesMakeTheProductInfoStale) {
  const uint8_t off[] = {0};
  const uint8_t on[] = {1};
  const uint8_t overnight[] = {22, 30, 6, 45};
  const uint8_t daytime[] = {8, 0, 18, 0};
  Window window;
  EXPECT_FALSE(window.standby_mode_stable());  // No product info yet
  window.product_received();
  EXPECT_TRUE(window.standby_mode_stable());
  EXPECT_FALSE(window.reported(101, off));
  EXPECT_FALSE(window.reported(102, overnight));
  EXPECT_FALSE(window.reported(102, overnight));  // The same value again
  EXPECT_TRUE(window.standby_mode_stable());
  EXPECT_TRUE(window.reported(102, daytime));
  EXPECT_FALSE(window.standby_mode_stable());
  EXPECT_FALSE(window.reported(102, overnight));  // Already stale: no second query
  window.product_received();
  EXPECT_TRUE(window.standby_mode_stable());
  // Switched on: the clock task may change the sleep mode at any minute, also after a new product info
  EXPECT_FALSE(window.reported(101, on));  // First report after the product info
  EXPECT_FALSE(window.standby_mode_stable());
  window.product_received();
  EXPECT_FALSE(window.reported(101, on));
  EXPECT_FALSE(window.standby_mode_stable());
  EXPECT_TRUE(window.reported(101, off));
  window.product_received();
  EXPECT_TRUE(window.standby_mode_stable());
  EXPECT_FALSE(window.written(2));
  EXPECT_TRUE(window.written(102));
  EXPECT_FALSE(window.standby_mode_stable());
  window.product_received();
  window.mcu_restarted();
  EXPECT_FALSE(window.standby_mode_stable());
}

}  // namespace esphome::tuya::testing

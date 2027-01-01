#include <gtest/gtest.h>
#include "esphome/components/libretiny_power_management/tuya_wake_lines.h"

namespace esphome::libretiny_power_management::testing {

TEST(TuyaWakeLines, WxuNumbering) {
  // HC32 firmware 1.3.1, written for the WXU: PA20 in, PB4 out.
  const TuyaWakeLines lines = map_tuya_wake_lines_xr806(20, 28);
  EXPECT_EQ(lines.wake_input, 20);
  EXPECT_EQ(lines.mcu_wake, 36);
  EXPECT_EQ(map_tuya_wake_lines_xr806(11, 5).mcu_wake, 5);
  EXPECT_EQ(map_tuya_wake_lines_xr806(19, -1).mcu_wake, -1);
}

TEST(TuyaWakeLines, T3uPadsOfTheSameHousing) {
  // MCU 1.0.9, written for the T3-U: P32 is pad 9 (PA20), P16 is pad 2 (PB4).
  const TuyaWakeLines lines = map_tuya_wake_lines_xr806(32, 16);
  EXPECT_EQ(lines.wake_input, 20);
  EXPECT_EQ(lines.mcu_wake, 36);
}

TEST(TuyaWakeLines, UnknownPinsStayUnmapped) {
  const TuyaWakeLines lines = map_tuya_wake_lines_xr806(7, 9);
  EXPECT_EQ(lines.wake_input, -1);
  EXPECT_EQ(lines.mcu_wake, -1);
  EXPECT_EQ(map_tuya_wake_lines_xr806(-1, -1).wake_input, -1);
}

TEST(TuyaWakeLines, Bk7236) {
  // Native T3-U pins stay as they are; WXU numbering maps to the T3-U pads in the same place
  EXPECT_EQ(map_tuya_wake_line_bk7236(32, true), 32);
  EXPECT_EQ(map_tuya_wake_line_bk7236(20, false), 32);
  EXPECT_EQ(map_tuya_wake_line_bk7236(28, false), 16);
  EXPECT_EQ(map_tuya_wake_line_bk7236(7, false), -1);
  EXPECT_EQ(map_tuya_wake_line_bk7236(-1, true), -1);
}

}  // namespace esphome::libretiny_power_management::testing

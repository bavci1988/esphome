#pragma once

#include <cstdint>

namespace esphome::libretiny_power_management {

/// The wake lines of a Tuya MCU, mapped to GPIO numbers of this chip.
struct TuyaWakeLines {
  int wake_input{-1};  ///< MCU to module
  int mcu_wake{-1};    ///< module to MCU
};

/// Tuya product info names the wake lines in the pin numbering of the module the MCU firmware was written for. A WXU
/// (XR806) numbers PA0..PA23 as 0..23 and PB0.. as 24..; a T3-U (BK7236) in the same housing uses its own GPIO
/// numbers. The pads both modules share decide the mapping: T3-U P32 is pad 9 (WXU PA20), T3-U P16 is pad 2 (WXU PB4).

/// XR806 (PA0..PA31 = 0..31, PB0.. = 32..); its wake inputs on WXU pads are PA11..PA13, PA19 and PA20.
inline TuyaWakeLines map_tuya_wake_lines_xr806(int wake_gpio, int mcu_wake_gpio) {
  TuyaWakeLines lines;
  if (wake_gpio == 11 || wake_gpio == 12 || wake_gpio == 13 || wake_gpio == 19 || wake_gpio == 20) {
    lines.wake_input = wake_gpio;
    if (mcu_wake_gpio >= 0 && mcu_wake_gpio < 24) {
      lines.mcu_wake = mcu_wake_gpio;
    } else if (mcu_wake_gpio >= 24 && mcu_wake_gpio < 48) {
      lines.mcu_wake = 32 + (mcu_wake_gpio - 24);
    }
    return lines;
  }
  // T3-U numbering
  if (wake_gpio == 32)
    lines.wake_input = 20;
  if (mcu_wake_gpio == 16)
    lines.mcu_wake = 32 + 4;
  return lines;
}

/// BK7236, BK7239N: a GPIO of the chip as it is (native), else WXU numbering for the pads the T3-U has in the same
/// place.
inline int map_tuya_wake_line_armino(int gpio, bool native) {
  if (gpio < 0)
    return -1;
  if (native)
    return gpio;
  if (gpio == 20)  // PA20, pad 9
    return 32;
  if (gpio == 28)  // PB4, pad 2
    return 16;
  return -1;
}

}  // namespace esphome::libretiny_power_management

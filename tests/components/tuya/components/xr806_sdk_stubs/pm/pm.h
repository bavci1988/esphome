/* Host stand-in for the XR806 SDK header: entering standby. In the simulation this call "sleeps" by moving the
   simulated time to the next wake event. */
#ifndef XR806_SDK_STUB_PM_PM_H
#define XR806_SDK_STUB_PM_PM_H

#include <stdint.h>

enum suspend_state_t { PM_MODE_ON = 0, PM_MODE_SLEEP = 1, PM_MODE_STANDBY = 2 };

int pm_enter_mode_timeout(enum suspend_state_t state, uint32_t timeout_ms);
void pm_set_debug_mask(uint16_t mask);

#endif /* XR806_SDK_STUB_PM_PM_H */

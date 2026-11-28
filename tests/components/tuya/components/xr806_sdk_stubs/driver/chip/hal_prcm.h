/* Host stand-in for the XR806 SDK header: the wake input debounce calls of the standby controller. */
#ifndef XR806_SDK_STUB_DRIVER_CHIP_HAL_PRCM_H
#define XR806_SDK_STUB_DRIVER_CHIP_HAL_PRCM_H

#include <stdint.h>

void HAL_PRCM_SetWakeupDebClk0(uint32_t value);
void HAL_PRCM_SetWakeupIOxDebSrc(uint32_t io, uint32_t source);
void HAL_PRCM_SetWakeupIOxDebounce(uint32_t io, uint32_t value);

#endif /* XR806_SDK_STUB_DRIVER_CHIP_HAL_PRCM_H */

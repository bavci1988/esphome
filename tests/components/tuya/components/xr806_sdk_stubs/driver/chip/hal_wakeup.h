/* Host stand-in for the XR806 SDK header: the wake sources of a standby. */
#ifndef XR806_SDK_STUB_DRIVER_CHIP_HAL_WAKEUP_H
#define XR806_SDK_STUB_DRIVER_CHIP_HAL_WAKEUP_H

#include <stdint.h>

typedef enum { WKUPIO_WK_MODE_FALLING_EDGE = 0, WKUPIO_WK_MODE_RISING_EDGE = 1 } WKUPIO_WK_MODE;

int32_t HAL_Wakeup_SetTimer_mS(uint32_t ms);
int32_t HAL_Wakeup_ClrTimer(void);
void HAL_Wakeup_SetIO(uint32_t io, WKUPIO_WK_MODE mode, uint32_t pull);
void HAL_Wakeup_ClrIO(uint32_t io);
int32_t HAL_Wakeup_CheckIOMode(void);
void HAL_Wakeup_SetEvent(uint32_t event);
uint32_t HAL_Wakeup_GetEvent(void);

#endif /* XR806_SDK_STUB_DRIVER_CHIP_HAL_WAKEUP_H */

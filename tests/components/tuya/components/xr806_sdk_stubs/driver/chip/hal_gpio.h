/* Host stand-in for the XR806 SDK header: the GPIO calls the standby controller makes. The simulation implements
   them (xr806_standby_sim.cpp). */
#ifndef XR806_SDK_STUB_DRIVER_CHIP_HAL_GPIO_H
#define XR806_SDK_STUB_DRIVER_CHIP_HAL_GPIO_H

#include <stdint.h>

typedef enum { GPIO_PORT_A = 0, GPIO_PORT_B = 1 } GPIO_Port;
typedef uint32_t GPIO_Pin;
typedef enum { GPIO_PIN_LOW = 0, GPIO_PIN_HIGH = 1 } GPIO_PinState;
typedef enum { GPIOx_Pn_F0_INPUT = 0, GPIOx_Pn_F1_OUTPUT = 1, GPIOx_Pn_F6_EINT = 6 } GPIO_WorkMode;
typedef enum { GPIO_PULL_NONE = 0, GPIO_PULL_UP = 1, GPIO_PULL_DOWN = 2 } GPIO_PullType;

typedef struct {
  GPIO_WorkMode mode;
  int driving;
  GPIO_PullType pull;
} GPIO_InitParam;

void HAL_GPIO_Init(GPIO_Port port, GPIO_Pin pin, const GPIO_InitParam *param);
void HAL_GPIO_GetConfig(GPIO_Port port, GPIO_Pin pin, GPIO_InitParam *param);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_Port port, GPIO_Pin pin);

#endif /* XR806_SDK_STUB_DRIVER_CHIP_HAL_GPIO_H */

/* Host stand-in for the XR806 SDK header: the log UART's line status, which the standby controller polls. */
#ifndef XR806_SDK_STUB_DRIVER_CHIP_HAL_UART_H
#define XR806_SDK_STUB_DRIVER_CHIP_HAL_UART_H

#include <stdint.h>

typedef enum { UART0_ID = 0, UART1_ID = 1, UART2_ID = 2 } UART_ID;
typedef struct {
  volatile uint32_t LINE_STATUS;
} UART_T;
#define UART_TX_EMPTY_BIT (1U << 6)

UART_T *HAL_UART_GetInstance(UART_ID id);

#endif /* XR806_SDK_STUB_DRIVER_CHIP_HAL_UART_H */

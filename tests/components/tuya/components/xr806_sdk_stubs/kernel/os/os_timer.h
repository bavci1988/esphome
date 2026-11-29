/* Host stand-in for the XR806 SDK header: only whether a timer runs, which is how the WLAN driver's stay-awake
   timer is read. */
#ifndef XR806_SDK_STUB_KERNEL_OS_OS_TIMER_H
#define XR806_SDK_STUB_KERNEL_OS_OS_TIMER_H

typedef struct {
  void *handle;
} OS_Timer_t;

#ifdef __cplusplus
extern "C" {
#endif
int OS_TimerIsActive(OS_Timer_t *timer);
#ifdef __cplusplus
}
#endif

#endif /* XR806_SDK_STUB_KERNEL_OS_OS_TIMER_H */

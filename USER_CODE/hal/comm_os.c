#include "comm_os.h"
#include "cmsis_os2.h"

/* 由 Comm_Analysis_Task 启动后绑定，启动前保持 NULL 避免在未启动调度器时触发通知 */
static volatile osThreadId_t s_comm_task_handle = NULL;

void comm_os_bind_current_task(void) {
  s_comm_task_handle = osThreadGetId();
  __DMB();
}

void comm_os_notify_from_isr(uint8_t port_idx) {
  osThreadId_t task = s_comm_task_handle;
  if (task == NULL || port_idx >= 31U) {
    return;
  }
  /* cmsis_os2.c 的 osThreadFlagsSet 在中断中会调用 xTaskNotifyFromISR 并执行 portYIELD_FROM_ISR */
  (void)osThreadFlagsSet(task, (1UL << port_idx));
}

void comm_os_notify_self(uint32_t mask) {
  osThreadId_t task = s_comm_task_handle;
  uint32_t valid_mask = mask & 0x7FFFFFFFUL;
  if (task != NULL && valid_mask != 0UL) {
    (void)osThreadFlagsSet(task, valid_mask);
    (void)osThreadYield();
  }
}

uint32_t comm_os_wait_flags(uint32_t mask, uint32_t timeout_ms) {
  uint32_t valid_mask = mask & 0x7FFFFFFFUL;
  if (valid_mask == 0UL) {
    (void)osDelay(timeout_ms);
    return 0U;
  }
  uint32_t flags = osThreadFlagsWait(valid_mask, osFlagsWaitAny, timeout_ms);
  /* CMSIS-RTOS v2 中 bit31 为 osFlagsError（含超时/参数错误） */
  if ((flags & 0x80000000UL) != 0UL) {
    return 0U;
  }
  return flags;
}

uint32_t comm_os_get_ms(void) { return osKernelGetTickCount(); }

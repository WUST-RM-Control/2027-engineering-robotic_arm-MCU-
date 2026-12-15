/**
 * @file    error_deal_task.c
 * @brief   基于 pending_bitmap 位图调度各失联设备非阻塞恢复状态机的任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : Error_DealHandle / Error_Deal_Task
 *          - 优先级      : osPriorityNormal (24)（CubeMX 现行值；建议后续调至 osPriorityNormal2 26）
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 事件触发（osal_notify_wait 阻塞等待 ERROR_WAKEUP_FLAG；多步恢复间 1 ms 让步）
 *          - WCET 预算   : <= 150 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "error_core.h"

#define ERROR_DEAL_RETRY_STEP_MS 1U

void Error_Deal_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();
  g_recovery_task_handle = osal_thread_self();

  uint32_t notified_bits = 0U;

  for (;;) {
    if (!osal_notify_wait(0xFFFFFFFFUL, OSAL_WAIT_FOREVER, &notified_bits)) {
      continue;
    }

    /* 若存在多步非阻塞恢复节点未走完，每次让出 1 ms 防止低优先级任务饥饿 */
    while (error_core_deal_pending() != 0) {
      osal_delay_ms(ERROR_DEAL_RETRY_STEP_MS);
    }
  }
}

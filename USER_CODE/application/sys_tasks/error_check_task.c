/**
 * @file    error_check_task.c
 * @brief   周期性消费各监控节点心跳并判定失联状态的守护任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : Error_CheckHandle / Error_Check_Task
 *          - 优先级      : osPriorityBelowNormal7 (23)（CubeMX 现行值；建议后续调至 osPriorityNormal 24）
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 200 Hz（5 ms osal_delay_until_ms 绝对周期延时）
 *          - WCET 预算   : <= 80 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "error_core.h"

#define ERROR_CHECK_FREQ_HZ 200U
#define ERROR_CHECK_PERIOD_MS (1000U / ERROR_CHECK_FREQ_HZ)

void Error_Check_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

  uint32_t last_wake_ms = osal_time_ms();

  for (;;) {
    error_core_update_all();
    osal_delay_until_ms(&last_wake_ms, ERROR_CHECK_PERIOD_MS);
  }
}

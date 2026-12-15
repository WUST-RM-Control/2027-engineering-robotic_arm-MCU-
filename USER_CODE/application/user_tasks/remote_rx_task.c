/**
 * @file    remote_rx_task.c
 * @brief   遥控数据消费、拨杆/键鼠边沿快照与断链看门狗保护任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : Remote_RxHandle / Remote_Rx_Task
 *          - 优先级      : osPriorityNormal1 (25)（CubeMX 现行值；建议后续调至 osPriorityAboveNormal1 33）
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 50 Hz（20 ms osal_delay_until_ms 绝对周期延时）
 *          - WCET 预算   : <= 100 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "Remote_Control.h"
#include "board_hardware.h"

#define REMOTE_RX_PERIOD_MS 20U
#define REMOTE_WATCHDOG_TIMEOUT_TICKS 25U /* 25 * 20 ms = 500 ms 无包判失联 */

void Remote_Rx_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

  uint32_t last_wake_ms = osal_time_ms();

  for (;;) {
    /* 1. 遥控断链看门狗：超时自动置位 C 档安全停机状态 */
    (void)Remote_Watchdog_Step(REMOTE_WATCHDOG_TIMEOUT_TICKS);

    /* 2. 原子锁存边沿对比所需的 Remote_Last，避免旧版 Remote_Save_Last_Data() 忙等 */
    uint32_t primask = osal_irq_save();
    if (Remote.If_Remote_Data_New != 0U) {
      Remote.If_Remote_Data_New = 0U;
      Remote_Last = Remote;
    }
    osal_irq_restore(primask);

#if BOARD_ENABLE_ROBO_CONTROL
    /* 待 RoboControl.c 迁入后在此执行遥控模式切换与控制意图分发 */
#endif

    osal_delay_until_ms(&last_wake_ms, REMOTE_RX_PERIOD_MS);
  }
}

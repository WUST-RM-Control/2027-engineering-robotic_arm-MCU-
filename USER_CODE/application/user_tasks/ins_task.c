/**
 * @file    ins_task.c
 * @brief   板载 IMU (BMI088) 数据采集与 QuaternionEKF 姿态解算任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : INSHandle / INS_Task
 *          - 优先级      : osPriorityHigh2 (42)
 *          - 栈空间      : 1024 * 4 Bytes
 *          - 周期/触发源 : 1 kHz（移植后由 SPI2 DMA / EXTI 通知或 osal_delay_until_ms 驱动；
 *                          当前 Bmi088/ 与 INS.c 暂排除在构建外，挂起等待禁止空转）
 *          - WCET 预算   : <= 250 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "board_hardware.h"

#if BOARD_ENABLE_IMU
#include "INS.h"
#define INS_TASK_PERIOD_MS 1U
#endif

void INS_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

#if BOARD_ENABLE_IMU
  INS_Init();
  uint32_t last_wake_ms = osal_time_ms();

  for (;;) {
    /* 待 Bmi088/ 与 INS.c 完成 H723 SPI2 适配后在此执行 1 kHz 采样与 EKF 更新 */
    osal_delay_until_ms(&last_wake_ms, INS_TASK_PERIOD_MS);
  }
#else
  /* 模块未启用时永久阻塞在任务通知上，不消耗 CPU 时间片 */
  for (;;) {
    (void)osal_flag_wait(0x01UL, OSAL_WAIT_FOREVER);
  }
#endif
}

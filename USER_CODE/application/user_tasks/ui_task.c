/**
 * @file    ui_task.c
 * @brief   裁判系统自定义 UI 与板载 LCD (SPI1) 低频刷新任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : UIHandle / UI_Task
 *          - 优先级      : osPriorityLow (8)
 *          - 栈空间      : 256 * 4 Bytes
 *          - 周期/触发源 : 事件触发或低频刷新（当前未启用，挂起等待禁止空转）
 *          - WCET 预算   : <= 500 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

void UI_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

  /* 当前未挂载裁判系统 UI / LCD 刷新业务：阻塞挂起等待按需唤醒，禁止 osDelay(1) 空转 */
  for (;;) {
    (void)osal_flag_wait(0x01UL, OSAL_WAIT_FOREVER);
  }
}

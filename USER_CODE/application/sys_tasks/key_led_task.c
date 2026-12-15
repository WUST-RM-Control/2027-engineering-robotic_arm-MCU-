/**
 * @file    key_led_task.c
 * @brief   板载用户按键扫描与状态指示灯刷新任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : Key_LedHandle / Key_Led_Task
 *          - 优先级      : osPriorityLow (8)（CubeMX 现行值；建议后续调至 osPriorityLow1 9）
 *          - 栈空间      : 128 * 4 Bytes（CubeMX 现行值；后续接状态灯驱动建议扩至 256 * 4 Bytes）
 *          - 周期/触发源 : 100 Hz（10 ms osal_delay_until_ms 绝对周期延时）
 *          - WCET 预算   : <= 50 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "Key.h"

#define KEY_LED_PERIOD_MS 10U

void Key_Led_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

  uint32_t last_wake_ms = osal_time_ms();

  for (;;) {
    /* 10 ms 周期扫描按键消抖与长/短按状态，保留 Get_Key_State() 给上层消费 */
    Key_Scan_Task();

    /* 状态灯预留刷新点：待 device/LED (SPI6 WS2812) 驱动接入后在此按系统状态刷灯 */
    osal_delay_until_ms(&last_wake_ms, KEY_LED_PERIOD_MS);
  }
}

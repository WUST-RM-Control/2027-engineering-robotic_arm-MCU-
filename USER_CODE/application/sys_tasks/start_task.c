/**
 * @file    start_task.c
 * @brief   系统最高优先级初始化任务，强覆盖 Core/Src/freertos.c 的 __weak
 * Start_Task
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : StartHandle / Start_Task
 *          - 优先级      : osPriorityRealtime7 (55)
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 开机一次性执行（初始化完成后自销毁回收栈内存）
 *          - WCET 预算   : 非阻塞一次性启动流程（未硬件验证，实机需 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "CAN_Driver.h"
#include "DWT.h"
#include "USART_Driver.h"
#include "board_init.h"
#include "main.h"
#include "usb_device.h"

void Start_Task(void *argument) {
  (void)argument;

  /* 1. 使能 DWT 周期计数器（H723 实际主频 SystemCoreClock = 550 MHz） */
  DWT_Init(SystemCoreClock);

  /* 2. 板级集中装配：error_core、电机表/O(1)查找表、CAN RX
   * 路由、通信端口表、人机外设 */
  (void)board_init();

  /* 3. 调度器启动后再打开底层通信外设中断，避免 RTOS 未就绪前进入 FromISR 回调
   */
  CAN_Init();
  USART_Init(); /* 当前串口硬件绑定置空（hw == NULL），自动跳过未绑定端口 */
  MX_USB_DEVICE_Init();

  /* 4. 广播系统就绪门控，放行所有等待初始化完成的工作任务 */
  osal_sys_set_ready();

  /* 5. 启动初始化完成，自销毁回收任务栈空间 */
  osal_thread_exit();
}

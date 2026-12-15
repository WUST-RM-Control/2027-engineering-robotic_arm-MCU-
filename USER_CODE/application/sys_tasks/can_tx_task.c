/**
 * @file    can_tx_task.c
 * @brief   FDCAN 发送排水与异常总线恢复守护任务（自 hal/CAN_Driver.c 迁出）
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : CAN_TXHandle / CAN_TX_Task
 *          - 优先级      : osPriorityHigh (40)
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 事件触发（osal_flag_wait，冷却退避期 5 ms 超时重试）
 *          - WCET 预算   : <= 150 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "CAN_Driver.h"

void CAN_TX_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();
  CAN_BindTxTask(osal_thread_self());

  for (;;) {
    uint8_t recover_waiting = CAN_ProcessPendingRecovery();
    if (CAN_TxDrainOnce() == 0U) {
      /* 冷却期内的总线恢复请求用短超时兜底重试，防止丢唤醒后卡死 */
      uint32_t timeout =
          (recover_waiting != 0U) ? CAN_RECOVER_POLL_MS : OSAL_WAIT_FOREVER;
      (void)osal_flag_wait(CAN_FLAG_TX_WAKEUP | CAN_FLAG_BUS_RECOVER, timeout);
    }
  }
}

/**
 * @file    comm_analysis_task.c
 * @brief   多串口/USB 流式解包、串口错误自愈与 USB 背压重臂任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : Comm_AnalysisHandle / Comm_Analysis_Task
 *          - 优先级      : osPriorityNormal1 (25)（CubeMX 现行值；建议后续调至 osPriorityAboveNormal2 34）
 *          - 栈空间      : 512 * 4 Bytes
 *          - 周期/触发源 : 事件触发（osal_comm_wait_flags 按端口位掩码阻塞唤醒）
 *          - WCET 预算   : <= 200 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "comm_core.h"

void Comm_Analysis_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();
  osal_comm_bind_task();

  uint32_t all_mask = comm_core_all_ports_mask();
  if (all_mask == 0UL) {
    all_mask = 0x01UL;
  }

  /* 绑定任务句柄前可能已有外设数据写入 rx_ring，先排空一次避免首包滞留 */
  comm_core_poll(all_mask);

  for (;;) {
    uint32_t flags = osal_comm_wait_flags(all_mask, OSAL_WAIT_FOREVER);
    if (flags != 0UL) {
      comm_core_poll(flags);
    }
  }
}

#ifndef __COMM_OS_H__
#define __COMM_OS_H__

#include "stm32g4xx.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 极短 PRIMASK 临界区：供 device/application 在不引入 FreeRTOS 头文件的前提下做快照同步 */
static inline uint32_t comm_os_irq_save(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static inline void comm_os_irq_restore(uint32_t primask) {
  if (primask == 0U) {
    __enable_irq();
  }
}

/* 将当前运行任务注册为通信解包任务（仅在调度器启动后由任务入口调用） */
void comm_os_bind_current_task(void);

/* 从 ISR 按端口位 (0..30) 唤醒通信解包任务（内部走 FromISR + portYIELD_FROM_ISR） */
void comm_os_notify_from_isr(uint8_t port_idx);

/* 端口单轮配额用尽时补置未处理位并主动让出 CPU，防饿死同级任务 */
void comm_os_notify_self(uint32_t mask);

/* 阻塞等待任意端口标志位或超时；超时或错误时返回 0 */
uint32_t comm_os_wait_flags(uint32_t mask, uint32_t timeout_ms);

/* 原子读取 1 kHz 系统毫秒节拍（ISR/任务上下文均可安全调用，无浮点运算） */
uint32_t comm_os_get_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_OS_H__ */

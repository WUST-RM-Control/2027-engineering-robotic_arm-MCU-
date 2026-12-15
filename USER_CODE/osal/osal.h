/**
 * @file    osal.h
 * @brief   OS 抽象层公共接口（仅依赖标准 C 类型，屏蔽 FreeRTOS / CMSIS-RTOS）
 *
 * @note    所有 USER_CODE/{common,device,hal,INT,srv} 层严禁直接包含 FreeRTOS.h 或
 *          cmsis_os2.h，统一通过本头文件访问临界区、系统就绪门控、任务通知与节拍。
 */
#ifndef __OSAL_H__
#define __OSAL_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 无限等待超时常量（毫秒） */
#define OSAL_WAIT_FOREVER 0xFFFFFFFFUL
/** 不阻塞立即返回超时常量（毫秒） */
#define OSAL_NO_WAIT 0UL

/** 不透明线程句柄（FreeRTOS 后端对应 TaskHandle_t） */
typedef void *osal_thread_t;

/** 线程优先级数值（与 CMSIS-RTOS v2 优先级标度一致） */
typedef int32_t osal_priority_t;

enum {
  OSAL_PRIO_LOW = 8,
  OSAL_PRIO_NORMAL = 24,
  OSAL_PRIO_ABOVE_NORMAL = 32,
  OSAL_PRIO_HIGH = 40,
  OSAL_PRIO_REALTIME = 48,
};

/*===| 临界区（嵌套安全，调度器启动前与 ISR 内均可调用） |===*/

/**
 * @brief  保存 PRIMASK 并屏蔽可屏蔽中断，进入极短临界区
 * @return 进入前的 PRIMASK 状态，供 osal_irq_restore() 配对恢复
 */
uint32_t osal_irq_save(void);

/**
 * @brief 恢复先前保存的中断屏蔽状态
 */
void osal_irq_restore(uint32_t primask);

/*===| 系统启动就绪门控 |===*/

/**
 * @brief 由 Start_Task 在全部驱动/设备/外设初始化完成后调用，广播系统就绪标志
 */
void osal_sys_set_ready(void);

/**
 * @brief 各工作任务进入主循环前调用，阻塞等待 Start_Task 完成初始化
 */
void osal_sys_wait_ready(void);

/*===| 内核与线程控制 |===*/

/**
 * @brief  判断 RTOS 调度器是否已进入运行态
 * @return true 已运行；false 尚未启动或已挂起
 */
bool osal_kernel_running(void);

/**
 * @brief 获取当前运行任务句柄
 */
osal_thread_t osal_thread_self(void);

/**
 * @brief 结束当前任务并回收任务栈内存（要求启用 INCLUDE_vTaskDelete）
 */
void osal_thread_exit(void);

/**
 * @brief 修改指定任务优先级（thread 为 NULL 时作用于当前任务）
 */
void osal_thread_set_priority(osal_thread_t thread, osal_priority_t prio);

/**
 * @brief 主动让出当前时间片给同优先级就绪任务
 */
void osal_thread_yield(void);

/*===| 任务通知 / 事件标志 |===*/

/**
 * @brief  任务上下文按位设置目标任务通知标志
 * @return 0 成功；-1 句柄为空或处于中断上下文
 */
int osal_flag_set(osal_thread_t thread, uint32_t flags);

/**
 * @brief  中断上下文按位设置目标任务通知标志（内部执行 portYIELD_FROM_ISR）
 * @return 0 成功；-1 句柄为空
 */
int osal_flag_set_from_isr(osal_thread_t thread, uint32_t flags);

/**
 * @brief  等待 mask 中的任意通知位并清除已匹配位（bit0..bit31 均可用）
 * @return 已触发并清除的匹配位掩码；超时或参数非法返回 0
 */
uint32_t osal_flag_wait(uint32_t mask, uint32_t timeout_ms);

/**
 * @brief  通用 32 位任务通知等待（对齐 xTaskNotifyWait 语义）
 * @param  clear_on_exit 退出时清除的位掩码
 * @param  timeout_ms    超时时间（ms），可传 OSAL_WAIT_FOREVER
 * @param  out_flags     输出接收到的完整通知位（可为 NULL）
 * @return true 收到通知；false 超时
 */
bool osal_notify_wait(uint32_t clear_on_exit, uint32_t timeout_ms,
                      uint32_t *out_flags);

/*===| 时间与周期控制 |===*/

/**
 * @brief 读取系统毫秒节拍（任务与 ISR 上下文均可安全调用）
 */
uint32_t osal_time_ms(void);

/**
 * @brief 相对延时 ms 毫秒
 */
void osal_delay_ms(uint32_t ms);

/**
 * @brief 绝对周期延时，用于固定频率任务（如 1 kHz / 200 Hz / 100 Hz）
 * @param last_wake_ms 上次唤醒时间戳指针，首次调用前应以 osal_time_ms() 初始化
 * @param period_ms    周期（毫秒）
 */
void osal_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms);

/*===| 通信解包任务通知辅助（替代原 hal/comm_os.*） |===*/

/**
 * @brief 将当前运行任务注册为通信解包任务（调度器启动后由任务入口调用）
 */
void osal_comm_bind_task(void);

/**
 * @brief 从 ISR 按端口位 (0..30) 唤醒通信解包任务
 */
void osal_comm_notify_from_isr(uint8_t port_idx);

/**
 * @brief 端口单轮配额用尽时补置未处理位并让出 CPU，防止饿死同级任务
 */
void osal_comm_notify_self(uint32_t mask);

/**
 * @brief 阻塞等待任意通信端口标志位或超时；超时返回 0
 */
uint32_t osal_comm_wait_flags(uint32_t mask, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __OSAL_H__ */

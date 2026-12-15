/**
 * @file    osal_freertos.c
 * @brief   OS 抽象层的 FreeRTOS 后端实现（USER_CODE 内唯一允许包含 FreeRTOS 头文件的底层文件）
 */
#include "osal.h"

#include "FreeRTOS.h"
#include "event_groups.h"
#include "stm32h7xx.h"
#include "task.h"

/* 要求 FreeRTOS tick 为 1 kHz，使毫秒与 tick 1:1 对应 */
_Static_assert(configTICK_RATE_HZ == 1000U,
               "osal_freertos assumes configTICK_RATE_HZ == 1000");

#define OSAL_SYS_READY_BIT (1UL << 0)

/* 静态事件组避免在系统启动门控中触发动态堆分配与懒初始化竞态 */
static StaticEventGroup_t s_sys_ready_evt_buf;
static EventGroupHandle_t s_sys_ready_evt = NULL;
static volatile uint8_t s_sys_ready = 0U;

/* 由 Comm_Analysis_Task 启动后绑定，启动前保持 NULL 防止误发通知 */
static volatile TaskHandle_t s_comm_task_handle = NULL;

static inline bool osal_in_isr(void) { return __get_IPSR() != 0U; }

static TickType_t osal_ms_to_ticks(uint32_t ms) {
  if (ms == OSAL_WAIT_FOREVER) {
    return portMAX_DELAY;
  }
  return pdMS_TO_TICKS(ms);
}

static void osal_ensure_sys_event(void) {
  uint32_t primask = osal_irq_save();
  if (s_sys_ready_evt == NULL) {
    s_sys_ready_evt = xEventGroupCreateStatic(&s_sys_ready_evt_buf);
  }
  osal_irq_restore(primask);
}

uint32_t osal_irq_save(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

void osal_irq_restore(uint32_t primask) {
  if (primask == 0U) {
    __enable_irq();
  }
}

void osal_sys_set_ready(void) {
  osal_ensure_sys_event();
  s_sys_ready = 1U;
  __DMB();
  if (s_sys_ready_evt != NULL) {
    (void)xEventGroupSetBits(s_sys_ready_evt, OSAL_SYS_READY_BIT);
  }
}

void osal_sys_wait_ready(void) {
  if (s_sys_ready != 0U) {
    return;
  }
  osal_ensure_sys_event();
  if (s_sys_ready != 0U || s_sys_ready_evt == NULL) {
    return;
  }
  /* xClearOnExit=pdFALSE，确保所有等待就绪的工作任务都能被广播放行 */
  (void)xEventGroupWaitBits(s_sys_ready_evt, OSAL_SYS_READY_BIT, pdFALSE,
                            pdTRUE, portMAX_DELAY);
}

bool osal_kernel_running(void) {
  return xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

osal_thread_t osal_thread_self(void) {
  return (osal_thread_t)xTaskGetCurrentTaskHandle();
}

void osal_thread_exit(void) { vTaskDelete(NULL); }

void osal_thread_set_priority(osal_thread_t thread, osal_priority_t prio) {
  if (prio < 0) {
    prio = 0;
  }
  if (prio >= (osal_priority_t)configMAX_PRIORITIES) {
    prio = (osal_priority_t)configMAX_PRIORITIES - 1;
  }
  vTaskPrioritySet((TaskHandle_t)thread, (UBaseType_t)prio);
}

void osal_thread_yield(void) { taskYIELD(); }

int osal_flag_set(osal_thread_t thread, uint32_t flags) {
  if (thread == NULL || osal_in_isr()) {
    return -1;
  }
  return (xTaskNotify((TaskHandle_t)thread, flags, eSetBits) == pdPASS) ? 0
                                                                        : -1;
}

int osal_flag_set_from_isr(osal_thread_t thread, uint32_t flags) {
  if (thread == NULL) {
    return -1;
  }
  BaseType_t higher_woken = pdFALSE;
  BaseType_t rc =
      xTaskNotifyFromISR((TaskHandle_t)thread, flags, eSetBits, &higher_woken);
  portYIELD_FROM_ISR(higher_woken);
  return (rc == pdPASS) ? 0 : -1;
}

uint32_t osal_flag_wait(uint32_t mask, uint32_t timeout_ms) {
  if (mask == 0U) {
    osal_delay_ms(timeout_ms);
    return 0U;
  }

  TickType_t start = xTaskGetTickCount();
  TickType_t total_wait = osal_ms_to_ticks(timeout_ms);

  for (;;) {
    TickType_t remain = total_wait;
    if (timeout_ms != OSAL_WAIT_FOREVER) {
      TickType_t elapsed = xTaskGetTickCount() - start;
      if (elapsed >= total_wait) {
        return 0U;
      }
      remain = total_wait - elapsed;
    }

    uint32_t val = 0U;
    if (xTaskNotifyWait(0U, mask, &val, remain) != pdTRUE) {
      return 0U;
    }

    uint32_t hit = val & mask;
    if (hit != 0U) {
      return hit;
    }
  }
}

bool osal_notify_wait(uint32_t clear_on_exit, uint32_t timeout_ms,
                      uint32_t *out_flags) {
  uint32_t val = 0U;
  BaseType_t ok =
      xTaskNotifyWait(0U, clear_on_exit, &val, osal_ms_to_ticks(timeout_ms));
  if (out_flags != NULL) {
    *out_flags = val;
  }
  return ok == pdTRUE;
}

uint32_t osal_time_ms(void) {
  if (osal_in_isr()) {
    return (uint32_t)xTaskGetTickCountFromISR();
  }
  return (uint32_t)xTaskGetTickCount();
}

void osal_delay_ms(uint32_t ms) {
  if (ms == OSAL_NO_WAIT) {
    taskYIELD();
    return;
  }
  vTaskDelay(osal_ms_to_ticks(ms));
}

void osal_delay_until_ms(uint32_t *last_wake_ms, uint32_t period_ms) {
  if (last_wake_ms == NULL) {
    return;
  }
  TickType_t last_tick = (TickType_t)(*last_wake_ms);
  (void)xTaskDelayUntil(&last_tick, pdMS_TO_TICKS(period_ms));
  *last_wake_ms = (uint32_t)last_tick;
}

void osal_comm_bind_task(void) {
  s_comm_task_handle = xTaskGetCurrentTaskHandle();
  __DMB();
}

void osal_comm_notify_from_isr(uint8_t port_idx) {
  TaskHandle_t task = s_comm_task_handle;
  if (task == NULL || port_idx >= 31U) {
    return;
  }
  (void)osal_flag_set_from_isr((osal_thread_t)task, (1UL << port_idx));
}

void osal_comm_notify_self(uint32_t mask) {
  TaskHandle_t task = s_comm_task_handle;
  uint32_t valid_mask = mask & 0x7FFFFFFFUL;
  if (task != NULL && valid_mask != 0UL) {
    (void)osal_flag_set((osal_thread_t)task, valid_mask);
    osal_thread_yield();
  }
}

uint32_t osal_comm_wait_flags(uint32_t mask, uint32_t timeout_ms) {
  uint32_t valid_mask = mask & 0x7FFFFFFFUL;
  if (valid_mask == 0UL) {
    osal_delay_ms(timeout_ms);
    return 0U;
  }
  return osal_flag_wait(valid_mask, timeout_ms);
}

//=====================================================================================
//                            error_solve_Task[错误监控与恢复任务]
//
//      Error_Check_Task : 200Hz 遍历 error 数组 —— 读在线标志、计数、
//                         判失联、往恢复任务的通知位里置位（见 error_core.h）
//
//      Error_Deal_task  : 阻塞等任务通知，按位调用对应设备的恢复函数；
//                         恢复函数没走完（返回 0）就把位重新置起来，
//                         下一轮接着跑，直到返回 1 才把状态复位
//
//      两个任务都不认识具体电机型号：恢复流程写在驱动里（ops->recover），
//      这里只管"什么时候调、调完怎么记账"。
//=====================================================================================

#include "FreeRTOS.h"
#include "task.h"

#include "error_core.h"

/*===| 监控频率：200Hz（5ms 一轮）|===*/
#define ERROR_CHECK_FREQ_HZ 200U
#define ERROR_CHECK_PERIOD_MS (1000U / ERROR_CHECK_FREQ_HZ)

/**
 * @brief 错误监控任务：200Hz 遍历 error 数组
 * @note  error_core_init() 在 main.c 里已经调用过，这里再调一次只是兜底
 *        （函数幂等），保证任务跑起来时表一定是建好的
 */
void Error_Check_Task(void *argument) {
  (void)argument;

  error_core_init();

  const TickType_t period = pdMS_TO_TICKS(ERROR_CHECK_PERIOD_MS);

  for (;;) {
    /* 读 if_online（读到 1 顺手清零）-> 计数 -> 到上限改状态 + 发通知 */
    error_core_update_all();

    /* 5ms 一轮。FreeRTOSConfig.h 没开 INCLUDE_vTaskDelayUntil，所以用
       vTaskDelay 定时：比严格 200Hz 慢一点点（每轮加上执行时间），
       对 100ms 量级的失联判定没有影响 */
    vTaskDelay(period);
  }
}

/**
 * @brief 错误恢复任务：等通知 -> 按位跑恢复函数
 * @note  恢复函数是非阻塞多步流程（比如"清故障 -> 等 1ms -> 使能"），
 *        没走完就把通知位重新置起来，下一轮马上接着跑
 */
void Error_Deal_task(void *argument) {
  (void)argument;

  /* 通知目标就是本任务：设备失联时 error_core_update() 往这里置位 */
  g_recovery_task_handle = xTaskGetCurrentTaskHandle();

  uint32_t notified_bits = 0U;

  for (;;) {
    /* 阻塞等通知：一个 bit 对应 error 数组里的一个下标
       （ulBitsToClearOnExit = 0xFFFFFFFF：取完就把位清掉） */
    if (xTaskNotifyWait(0U, 0xFFFFFFFFUL, &notified_bits, portMAX_DELAY) !=
        pdTRUE)
      continue;

    uint16_t count = error_core_count();

    for (uint16_t i = 0; i < count; i++) {
      error_ctx_t *ctx = error_core_get(i);
      if (ctx == NULL || ctx->recover_fn == NULL)
        continue;

      /* 位没置起来、状态也不是失联的：跳过。
         后面那个 state 判断兼作兜底：本轮 xTaskNotifyWait 退出时会把所有位
         清掉，处理期间新置的位会被一起清掉，光看 notified_bits 会漏一次恢复 */
      if ((notified_bits & ERROR_NOTIFY_BIT(i)) == 0U &&
          ctx->state != (uint8_t)ERR_LOST)
        continue;

      /* 状态已经不是失联（自己恢复了 / 上一轮刚复位）：丢掉过期通知 */
      if (ctx->state != (uint8_t)ERR_LOST)
        continue;

      int ret = ctx->recover_fn(ctx);

      if (ret == 1) {
        /* 恢复流程走完：状态复位，等下一次真的再失联才重新计数 */
        ctx->state = (uint8_t)ERR_NORMAL;
        ctx->counter = 0U;
      } else {
        /* 未完成：重新置位，下一轮继续跑剩下的步骤 */
        xTaskNotify(g_recovery_task_handle, ERROR_NOTIFY_BIT(i), eSetBits);
      }
    }
  }
}

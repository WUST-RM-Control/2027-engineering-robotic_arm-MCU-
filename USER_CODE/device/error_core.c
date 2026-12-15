//=====================================================================================
//                                 error_core[通用设备错误监控与恢复框架]
//
//      建表 + 位图调度 + 通用 ops 派发。本文件完全不感知具体外设/电机型号，
//      所有设备均在板级装配阶段经 error_core_register() 接入。
//=====================================================================================

#include "error_core.h"
#include <stddef.h>
#include <string.h>

/* 恢复任务句柄：由 Error_Deal_Task 启动后写入 */
osal_thread_t g_recovery_task_handle = NULL;

static error_ctx_t s_error_ctx[ERROR_DEV_MAX];
static volatile uint32_t s_pending_bitmap[ERROR_BITMAP_WORDS];
static uint16_t s_error_count = 0U;
static uint8_t s_error_inited = 0U;

int error_core_init(void) {
  if (s_error_inited != 0U) {
    return 0;
  }

  uint32_t primask = osal_irq_save();
  if (s_error_inited == 0U) {
    memset(s_error_ctx, 0, sizeof(s_error_ctx));
    for (uint16_t w = 0U; w < ERROR_BITMAP_WORDS; w++) {
      s_pending_bitmap[w] = 0U;
    }
    s_error_count = 0U;
    s_error_inited = 1U;
  }
  osal_irq_restore(primask);
  return 0;
}

int error_core_register(const error_node_cfg_t *cfg) {
  if (cfg == NULL || cfg->if_online == NULL) {
    return -1;
  }
  if (s_error_inited == 0U) {
    (void)error_core_init();
  }

  uint32_t primask = osal_irq_save();
  if (s_error_count >= ERROR_DEV_MAX) {
    osal_irq_restore(primask);
    return -1;
  }

  uint16_t id = s_error_count;
  error_ctx_t *ctx = &s_error_ctx[id];
  ctx->id = id;
  ctx->name = cfg->name;
  ctx->state = (uint8_t)ERR_NORMAL;
  ctx->counter = 0U;
  ctx->counter_limit = (cfg->counter_limit != 0U) ? cfg->counter_limit
                                                  : ERROR_COUNT_LIMIT_DEFAULT;
  ctx->if_online = cfg->if_online;
  ctx->ops = cfg->ops;
  ctx->user_ctx = cfg->user_ctx;
  s_error_count++;
  osal_irq_restore(primask);

  return (int)id;
}

uint16_t error_core_count(void) { return s_error_count; }

error_ctx_t *error_core_get(uint16_t id) {
  if (id >= s_error_count) {
    return NULL;
  }
  return &s_error_ctx[id];
}

void error_core_request_recover(uint16_t id) {
  if (id >= s_error_count) {
    return;
  }

  uint16_t word = (uint16_t)(id >> 5U);
  uint32_t bit_mask = 1UL << (id & 31U);

  uint32_t primask = osal_irq_save();
  s_pending_bitmap[word] |= bit_mask;
  osal_irq_restore(primask);

  if (g_recovery_task_handle != NULL) {
    (void)osal_flag_set(g_recovery_task_handle, ERROR_WAKEUP_FLAG);
  }
}

void error_core_update(error_ctx_t *ctx) {
  if (ctx == NULL || ctx->if_online == NULL) {
    return;
  }

  /* 一次性消费在线心跳；仅被动监控（无 recover）的节点恢复心跳后自动回 NORMAL */
  if (*ctx->if_online != 0U) {
    *ctx->if_online = 0U;
    ctx->counter = 0U;
    if (ctx->ops == NULL || ctx->ops->recover == NULL) {
      ctx->state = (uint8_t)ERR_NORMAL;
    }
    return;
  }

  if (ctx->counter < ctx->counter_limit) {
    ctx->counter++;
  }
  if (ctx->counter < ctx->counter_limit) {
    return;
  }

  ctx->counter = 0U;
  uint8_t notify_ready = (g_recovery_task_handle != NULL) ? 1U : 0U;
  if (ctx->ops != NULL && ctx->ops->on_lost != NULL) {
    if (ctx->ops->on_lost(ctx, notify_ready) == 0) {
      return;
    }
  }

  ctx->state = (uint8_t)ERR_LOST;
  if (notify_ready != 0U && ctx->ops != NULL && ctx->ops->recover != NULL) {
    error_core_request_recover(ctx->id);
  }
}

void error_core_update_all(void) {
  for (uint16_t i = 0U; i < s_error_count; i++) {
    error_core_update(&s_error_ctx[i]);
  }
}

int error_core_deal_pending(void) {
  uint32_t pending[ERROR_BITMAP_WORDS];
  uint32_t primask = osal_irq_save();
  for (uint16_t w = 0U; w < ERROR_BITMAP_WORDS; w++) {
    pending[w] = s_pending_bitmap[w];
    s_pending_bitmap[w] = 0U;
  }
  osal_irq_restore(primask);

  int more = 0;
  for (uint16_t w = 0U; w < ERROR_BITMAP_WORDS; w++) {
    uint32_t bits = pending[w];
    while (bits != 0U) {
      uint32_t bit = (uint32_t)__builtin_ctz(bits);
      bits &= ~(1UL << bit);

      uint16_t id = (uint16_t)((w << 5U) + bit);
      if (id >= s_error_count) {
        continue;
      }

      error_ctx_t *ctx = &s_error_ctx[id];
      if (ctx->state != (uint8_t)ERR_LOST) {
        continue;
      }

      if (ctx->ops == NULL || ctx->ops->recover == NULL) {
        ctx->state = (uint8_t)ERR_NORMAL;
        ctx->counter = 0U;
        continue;
      }

      if (ctx->ops->recover(ctx) == 1) {
        ctx->state = (uint8_t)ERR_NORMAL;
        ctx->counter = 0U;
        if (ctx->ops->on_recovered != NULL) {
          ctx->ops->on_recovered(ctx);
        }
      } else {
        uint32_t pm = osal_irq_save();
        s_pending_bitmap[w] |= (1UL << bit);
        osal_irq_restore(pm);
        more = 1;
      }
    }
  }

  return more;
}

//=====================================================================================
//                                 error_core[通用设备错误监控与恢复框架]
//
//      把"设备失联 -> 通知恢复任务 -> 跑设备自己的恢复流程 -> 状态复位"从具体
//      外设与业务层中彻底剥离，支持任意数量（默认最多 64 台，bitmap 分字）监控节点：
//
//        1. 初始化阶段调用 error_core_init() 后，通过 error_core_register()
//           将电机、通信端口超时节点、IMU、超电、夹爪等统一注册为监控节点
//        2. Error_Check_Task 以 200 Hz 周期调用 error_core_update_all()
//        3. Error_Deal_Task 阻塞等待通知，唤醒后调用 error_core_deal_pending()
//           按 pending_bitmap[] 位图逐个推进多步非阻塞 recover() 状态机
//
//      本模块不认识任何具体设备型号（无 motor_init.h / 驱动头文件依赖），所有差异化
//      行为均通过 error_ops_t (on_lost / recover / on_recovered) 统一派发。
//=====================================================================================

#ifndef __ERROR_CORE_H__
#define __ERROR_CORE_H__

#include "osal.h"
#include <stdint.h>

/*===|==================== 一、容量与状态定义 ====================|===*/

/**
 * @brief 设备状态
 */
typedef enum {
  ERR_NORMAL = 0, /* 正常：周期内读到过在线心跳或已完成恢复 */
  ERR_LOST = 1,   /* 失联：连续 counter_limit 次未读到在线心跳 */
} error_state_t;

/**
 * @brief 失联判定计数上限（200 Hz 轮询 × 20 = 100 ms 无心跳判失联）
 */
#ifndef ERROR_COUNT_LIMIT_DEFAULT
#define ERROR_COUNT_LIMIT_DEFAULT 20U
#endif

/**
 * @brief 监控节点容量上限（使用 uint32_t 位图数组，突破 32 台上限）
 */
#ifndef ERROR_DEV_MAX
#define ERROR_DEV_MAX 64U
#endif

#define ERROR_BITMAP_WORDS ((ERROR_DEV_MAX + 31U) / 32U)

/**
 * @brief 通知 Error_Deal_Task 的统一唤醒标志位（实际待处理节点由位图承载）
 */
#define ERROR_WAKEUP_FLAG 0x01UL

struct error_ctx_t;

/**
 * @brief 设备错误监控操作表（所有差异化行为通过本回调表注入）
 */
typedef struct {
  /**
   * @brief 失联判定前钩子（可选）
   * @param notify_ready 1=恢复任务句柄已就绪；0=恢复任务尚未绑定
   * @return 1=允许置为 ERR_LOST 并在有 recover 时触发恢复；0=抑制本次失联通知
   */
  int (*on_lost)(struct error_ctx_t *ctx, uint8_t notify_ready);

  /**
   * @brief 非阻塞恢复步进函数（可选；NULL 表示仅监测失联，不执行主动恢复）
   * @return 1=恢复流程已结束（状态复位为 ERR_NORMAL）；0=流程尚未结束，下轮继续推进
   * @note   必须保证有限步内返回 1 或进入退避，避免恢复任务无意义空转
   */
  int (*recover)(struct error_ctx_t *ctx);

  /**
   * @brief 恢复完成钩子（可选）：recover 返回 1 且状态复位为 ERR_NORMAL 后调用
   */
  void (*on_recovered)(struct error_ctx_t *ctx);
} error_ops_t;

/**
 * @brief 监控节点注册配置描述符
 */
typedef struct {
  const char *name;            /* 设备调试名称 */
  volatile uint8_t *if_online; /* 一次性消费心跳标志（接收有效数据时置 1） */
  uint16_t counter_limit;      /* 判定失联计数上限（0 表示采用 ERROR_COUNT_LIMIT_DEFAULT） */
  const error_ops_t *ops;      /* 操作表（可为 NULL，仅记录 ERR_LOST 状态） */
  void *user_ctx;              /* 设备适配器透传指针 */
} error_node_cfg_t;

/**
 * @brief 一个被监控设备的错误上下文
 */
typedef struct error_ctx_t {
  uint16_t id;                 /* 全局监控节点下标 [0, ERROR_DEV_MAX) */
  const char *name;            /* 设备调试名称 */
  volatile uint8_t state;      /* error_state_t 当前状态 */
  uint16_t counter;            /* 连续"读到离线"的次数 */
  uint16_t counter_limit;      /* 判定失联的计数上限 */
  volatile uint8_t *if_online; /* 设备的在线心跳标志 */
  const error_ops_t *ops;      /* 设备恢复操作表 */
  void *user_ctx;              /* 适配器上下文 */
} error_ctx_t;

/*===|==================== 二、恢复任务句柄 ====================|===*/

/**
 * @brief 恢复任务（Error_Deal_Task）句柄，由任务启动后通过 osal_thread_self() 写入
 */
extern osal_thread_t g_recovery_task_handle;

/*===|==================== 三、框架 API ====================|===*/

/**
 * @brief 初始化错误监控框架（幂等，重复调用不清空已注册节点）
 * @return 0 成功
 */
int error_core_init(void);

/**
 * @brief 注册一个通用设备监控节点
 * @return >=0 分配的节点 ID；-1 参数非法或监控表已满
 */
int error_core_register(const error_node_cfg_t *cfg);

/**
 * @brief 当前已注册的监控节点总数
 */
uint16_t error_core_count(void);

/**
 * @brief 按 ID 获取监控上下文，越界返回 NULL
 */
error_ctx_t *error_core_get(uint16_t id);

/**
 * @brief 更新单个监控节点状态（约定 200 Hz 调用）
 */
void error_core_update(error_ctx_t *ctx);

/**
 * @brief 遍历全部已注册监控节点并更新状态（由 Error_Check_Task 调用）
 */
void error_core_update_all(void);

/**
 * @brief 将指定节点置入 pending_bitmap 并唤醒恢复任务
 */
void error_core_request_recover(uint16_t id);

/**
 * @brief 处理当前 pending_bitmap 中的所有待恢复节点（由 Error_Deal_Task 调用）
 * @return 1=仍有节点处于多步恢复待继续推进；0=本轮所有挂起节点已处理完毕
 */
int error_core_deal_pending(void);

#endif /* __ERROR_CORE_H__ */

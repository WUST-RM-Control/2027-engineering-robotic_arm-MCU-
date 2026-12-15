//=====================================================================================
//                                Motor_LINGKONG_Driver[凌空电机驱动]
//
//      单通道驱动：一条报文一个电机，set_value 直接发转矩电流，不参与提交管理器。
//      驱动内部无 per-device static 状态：每台电机一块上下文，probe 阶段挂上。
//=====================================================================================

#include "Motor_LINGKONG_Driver.h"
#include "CAN_Driver.h"

#define MOTOR_LK_CTX_MAX 16U

/*===| 失联恢复参数 |===*/
#define MOTOR_LK_REPLY_TIMEOUT_MS 10U       // 单帧状态/清错/位置反馈等待超时[ms]
#define MOTOR_LK_ENABLE_SETTLE_MS 3U        // 0x88 使能后与 0xA1(0) 错开间隔[ms]
#define MOTOR_LK_BOOT_WAIT_MS 250U          // 0x07 重启（等同重新上电）等待时间[ms]
#define MOTOR_LK_HOLDOFF_MS 200U            // 不可清故障或重启后仍无应答的退避间隔[ms]
#define MOTOR_LK_RECOVER_TRIES 3U           // 连续无回应重启阈值与单轮清错上限
#define MOTOR_LK_CMD_READ_STATUS 0x9AU
#define MOTOR_LK_CMD_CLEAR_ERROR 0x9BU
#define MOTOR_LK_CMD_REBOOT 0x07U
#define MOTOR_LK_CMD_ENABLE 0x88U
#define MOTOR_LK_CMD_DISABLE 0x80U
#define MOTOR_LK_CMD_CURRENT 0xA1U
#define MOTOR_LK_STATE_ON 0x00U
#define MOTOR_LK_STATE_OFF 0x10U

/*===|==================== 底层协议函数 ====================|===*/

/* 发送只包含命令字、其余字节补零的协议帧。 */
static void Motor_LK_Send_Command(FDCAN_HandleTypeDef *hfdcan, uint16_t can_id,
                                  uint8_t command) {
  uint8_t data[8] = {command};
  CAN_Send_Data(hfdcan, can_id, data);
}

/**
 * @brief 读取凌空电机状态2命令
 */
void Motor_LK_Send_Storage_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID) {
  Motor_LK_Send_Command(hfdcan, CAN_ID, 0x9CU);
}

/**
 * @brief 凌空电机反馈数据
 *
 * @param 电机发送的数组
 * @param 要存储到的电机数据结构体
 */
void Motor_LK_Storage_Data(uint8_t *Data, Motor_Data_StructTypeDef *data) {
  if (Data[0] != 0xA1U)
    return;

  /*===| 协议解包 |===*/
  data->Temperature = (int8_t)Data[1];
  data->Torque = (int16_t)(Data[3] << 8 | Data[2]);
  /* 保留既有型号速度比例：原始值/60 RPM，转换为 rad/s。 */
  data->Velocity_RadS = (int16_t)(Data[5] << 8 | Data[4]) * (RPM_TO_RAD_S / 60.0f);
  data->Encoder = (uint16_t)(Data[7] << 8 | Data[6]);           // 0~65535

  float raw_angle = data->Encoder * CONTROL_TWO_PI / 65536.0f;

  /*===| 得到总角度值 |===*/
  if (data->Position_Initialized && data->Encoder - data->Encoder_Last > 32768)
    data->Round--;
  else if (data->Position_Initialized && data->Encoder - data->Encoder_Last < -32768)
    data->Round++;
  float raw_total = CONTROL_TWO_PI * (data->Round + data->Encoder / 65536.0f);

  /*===| 记录状态 |===*/
  data->Encoder_Last = data->Encoder;
  motor_store_position(data, raw_angle, raw_total);

  data->If_Online = 1;
}

/**
 * @brief 凌空电机使能
 */
void Motor_LK_CMD_Enable(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID) {
  Motor_LK_Send_Command(hfdcan, CAN_ID, 0x88U);
}

/**
 * @brief 凌空电机失能
 */
void Motor_LK_CMD_Disable(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID) {
  Motor_LK_Send_Command(hfdcan, CAN_ID, 0x80U);
}

/**
 * @brief 凌空电机清除错误
 */
void Motor_LK_CMD_ClearErr(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID) {
  Motor_LK_Send_Command(hfdcan, CAN_ID, MOTOR_LK_CMD_CLEAR_ERROR);
}

/**
 * @brief 将已注册凌空电机当前位置设为软件零点（不发送硬件设零命令）
 */
void Motor_LK_CMD_SetZero(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID) {
  motor_set_zero(motor_find_by_tx_id(hfdcan, CAN_ID));
}

/**
 * @brief 凌空电机转矩电流控制
 *
 * @param Current 转矩电流指令
 */
void Motor_LK_SendCurrent(FDCAN_HandleTypeDef *hfdcan, uint16_t CAN_ID,
                          int16_t Current) {
  uint8_t LK_SendCurrent_Data[8] = {MOTOR_LK_CMD_CURRENT};
  LK_SendCurrent_Data[4] = (uint8_t)(Current & 0xFF);
  LK_SendCurrent_Data[5] = (uint8_t)((Current >> 8) & 0xFF);
  CAN_Send_Data(hfdcan, CAN_ID, LK_SendCurrent_Data);
}

/*===|==================== 驱动上下文与操作表 ====================|===*/

/**
 * @brief 恢复状态机的阶段
 */
typedef enum {
  LK_RECOVER_IDLE = 0,      // 正常使能：允许下发控制电流
  LK_RECOVER_STOPPED,       // 上层已停机：仅允许零电流采位置
  LK_RECOVER_START,         // 检测到失联：封锁控制输出，准备发 0x9A 探测
  LK_RECOVER_WAIT_STATUS,   // 已发 0x9A，等待状态与错误码回包
  LK_RECOVER_WAIT_CLEAR,    // 已发 0x9B，等待清错状态回包
  LK_RECOVER_WAIT_ENABLE,   // 已发 0x88，间隔数毫秒后再发 0xA1(0) 探测反馈
  LK_RECOVER_WAIT_FEEDBACK, // 已发 0xA1(0)，等待位置反馈确认上线
  LK_RECOVER_WAIT_BOOT,     // 已发 0x07 重启（无回包），静默等待上电完成
  LK_RECOVER_HOLDOFF,       // 持续硬件保护或重启后仍无应答，退避后再探测
} lk_recover_state_t;

/* 单步恢复最多发送一帧，先原子更新状态再在临界区外入队 CAN 报文。 */
typedef enum {
  LK_TX_NONE = 0,
  LK_TX_READ_STATUS,
  LK_TX_CLEAR_ERROR,
  LK_TX_ENABLE,
  LK_TX_DISABLE,
  LK_TX_ZERO_CURRENT,
  LK_TX_REBOOT,
} lk_tx_action_t;

typedef struct {
  volatile lk_recover_state_t state;
  uint8_t no_reply_tries;
  uint8_t clear_tries;
  uint8_t enable_tries;
  uint8_t post_boot;
  uint32_t request_cycle;
  uint32_t feedback_snapshot;
} lk_recover_t;

/* 状态 1 和清故障使用同一反馈布局，电压、电流保留协议定点精度。 */
typedef struct {
  int16_t voltage_cV;
  int16_t current_cA;
  uint8_t motor_state;
  volatile uint8_t reply_ready; // 中断写入，任务在临界区读取或清零
} lk_status_t;

typedef struct {
  motor_ctx_t base;
  float current_max; // set_value 限幅（单位同 set_value 入参），probe 时按型号写死
  float raw_per_unit; // set_value 入参 × 它 = 协议原始值；原始值型号为 1
  lk_status_t status;
  lk_recover_t recover;
} lk_ctx_t;

static lk_ctx_t s_lk_ctx[MOTOR_LK_CTX_MAX];
static uint8_t s_lk_ctx_used;

/* 解析 0x9A/0x9B 状态回包并更新 Error；仅当前等待阶段的匹配回包置位 reply_ready。 */
static void Motor_LK_Store_Status(motor_device_t *dev, lk_ctx_t *ctx,
                                  const uint8_t *data) {
  const uint8_t cmd = data[0];
  if (cmd != MOTOR_LK_CMD_READ_STATUS && cmd != MOTOR_LK_CMD_CLEAR_ERROR)
    return;

  dev->data.Temperature = (int8_t)data[1];
  ctx->status.voltage_cV = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
  ctx->status.current_cA = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
  ctx->status.motor_state = data[6];
  dev->data.Error = data[7];

  const lk_recover_state_t state = ctx->recover.state;
  if ((state == LK_RECOVER_WAIT_STATUS && cmd == MOTOR_LK_CMD_READ_STATUS) ||
      (state == LK_RECOVER_WAIT_CLEAR && cmd == MOTOR_LK_CMD_CLEAR_ERROR)) {
    ctx->status.reply_ready = 1U;
  }
}

/* 接收中断仅解包；只有接受的 0xA1 刷新电机框架的反馈计数和在线心跳。 */
static int Motor_LK_Ops_StorageData(motor_device_t *dev,
                                    const uint8_t *data) {
  if (dev == NULL || dev->ctx == NULL || data == NULL)
    return -1;
  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  if (data[0] == MOTOR_LK_CMD_READ_STATUS || data[0] == MOTOR_LK_CMD_CLEAR_ERROR) {
    Motor_LK_Store_Status(dev, ctx, data);
    return -1;
  }
  if (data[0] != MOTOR_LK_CMD_CURRENT ||
      (ctx->recover.state != LK_RECOVER_IDLE &&
       ctx->recover.state != LK_RECOVER_STOPPED &&
       ctx->recover.state != LK_RECOVER_WAIT_FEEDBACK))
    return -1;

  Motor_LK_Storage_Data((uint8_t *)data, &dev->data);
  if (ctx->raw_per_unit != 1.0f)
    dev->data.Torque /= ctx->raw_per_unit;
  return 0;
}

/* 普通启停走原使能指令；退避中收到显式使能则立即重启一轮探测。 */
static int Motor_LK_Ops_Enable(motor_device_t *dev) {
  if (dev == NULL || dev->ctx == NULL)
    return -1;
  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  uint8_t send_enable = 0U;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const lk_recover_state_t state = ctx->recover.state;
  if (state == LK_RECOVER_IDLE || state == LK_RECOVER_STOPPED) {
    ctx->recover.state = LK_RECOVER_IDLE;
    send_enable = 1U;
  } else if (state == LK_RECOVER_HOLDOFF) {
    ctx->recover.state = LK_RECOVER_START;
  }
  if (primask == 0U)
    __enable_irq();
  if (send_enable != 0U)
    Motor_LK_CMD_Enable(dev->hfdcan, dev->tx_id);
  return 0;
}

/* 停机切回 STOPPED 保持 C 档零电流采位置能力，不再锁死后续自愈。 */
static int Motor_LK_Ops_Disable(motor_device_t *dev) {
  if (dev == NULL)
    return -1;
  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  if (ctx != NULL) {
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ctx->recover.state = LK_RECOVER_STOPPED;
    ctx->recover.no_reply_tries = 0U;
    ctx->recover.clear_tries = 0U;
    ctx->recover.enable_tries = 0U;
    ctx->recover.post_boot = 0U;
    ctx->status.reply_ready = 0U;
    dev->output = 0.0f;
    if (primask == 0U)
      __enable_irq();
  }
  Motor_LK_CMD_Disable(dev->hfdcan, dev->tx_id);
  return 0;
}

/* 保留显式清错接口，恢复期间的清错由状态机独占。 */
static int Motor_LK_Ops_Clear(motor_device_t *dev) {
  const lk_ctx_t *ctx = (const lk_ctx_t *)dev->ctx;
  if (ctx == NULL || (ctx->recover.state != LK_RECOVER_IDLE &&
                      ctx->recover.state != LK_RECOVER_STOPPED))
    return -1;
  Motor_LK_CMD_ClearErr(dev->hfdcan, dev->tx_id);
  return 0;
}

/**
 * @brief 单通道提交：按本型号限幅后直接发转矩电流帧（无需等待 commit_all）
 * @note  恢复期间暂停常规 0xA1，避免与同 ID 0x147 诊断帧撞帧。
 */
static int Motor_LK_Ops_SetValue(motor_device_t *dev, float value) {
  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  if (ctx == NULL)
    return -1;

  const lk_recover_state_t state = ctx->recover.state;
  if (state != LK_RECOVER_IDLE && state != LK_RECOVER_STOPPED) {
    dev->output = 0.0f;
    return -1;
  }

  if (dev->enabled == 0U || state == LK_RECOVER_STOPPED) {
    dev->output = 0.0f;
    Motor_LK_SendCurrent(dev->hfdcan, dev->tx_id, 0);
    return 0;
  }

  /* 按本型号限幅并回写为"实际下发值"（单位同入参），再换成 int16 原始值 */
  float i_max = ctx->current_max;
  if (value > i_max)
    value = i_max;
  else if (value < -i_max)
    value = -i_max;
  dev->output = value;

  Motor_LK_SendCurrent(dev->hfdcan, dev->tx_id,
                       (int16_t)(value * ctx->raw_per_unit));
  return 0;
}

/* 新事务先清回包标志，超时从状态切换起算，包含总线排队。 */
static void Motor_LK_Start_Wait(lk_ctx_t *ctx, lk_recover_state_t state) {
  ctx->status.reply_ready = 0U;
  ctx->recover.state = state;
  ctx->recover.request_cycle = DWT->CYCCNT;
}

/* 无错误码后按当前启停状态决定直接发 0xA1(0) 或先发 0x88 使能。 */
static lk_tx_action_t Motor_LK_Resume_After_Clear(motor_device_t *dev,
                                                   lk_ctx_t *ctx) {
  lk_recover_t *rc = &ctx->recover;
  rc->clear_tries = 0U;
  if (ctx->status.motor_state == MOTOR_LK_STATE_ON) {
    rc->feedback_snapshot = dev->feedback_count;
    Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_FEEDBACK);
    return LK_TX_ZERO_CURRENT;
  }
  ++rc->enable_tries;
  Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_ENABLE);
  return LK_TX_ENABLE;
}

/* 连续无回应达到阈值发 0x07 重启；重启后仍无应答则退避后再试，避免刷死总线。 */
static lk_tx_action_t Motor_LK_Handle_No_Reply(lk_ctx_t *ctx) {
  lk_recover_t *rc = &ctx->recover;
  ++rc->no_reply_tries;
  if (rc->no_reply_tries < MOTOR_LK_RECOVER_TRIES) {
    Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_STATUS);
    return LK_TX_READ_STATUS;
  }
  rc->no_reply_tries = 0U;
  rc->clear_tries = 0U;
  rc->enable_tries = 0U;
  if (rc->post_boot != 0U) {
    Motor_LK_Start_Wait(ctx, LK_RECOVER_HOLDOFF);
    return LK_TX_NONE;
  }
  rc->post_boot = 1U;
  Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_BOOT);
  return LK_TX_REBOOT;
}

/* 在临界区外执行单帧发送，避免持锁调用 OS 唤醒接口且确保状态已先切换完成。 */
static void Motor_LK_Dispatch_Tx(motor_device_t *dev, lk_tx_action_t action) {
  switch (action) {
  case LK_TX_READ_STATUS:
    Motor_LK_Send_Command(dev->hfdcan, dev->tx_id, MOTOR_LK_CMD_READ_STATUS);
    break;
  case LK_TX_CLEAR_ERROR:
    Motor_LK_CMD_ClearErr(dev->hfdcan, dev->tx_id);
    break;
  case LK_TX_ENABLE:
    Motor_LK_CMD_Enable(dev->hfdcan, dev->tx_id);
    break;
  case LK_TX_DISABLE:
    Motor_LK_CMD_Disable(dev->hfdcan, dev->tx_id);
    break;
  case LK_TX_ZERO_CURRENT:
    Motor_LK_SendCurrent(dev->hfdcan, dev->tx_id, 0);
    break;
  case LK_TX_REBOOT:
    Motor_LK_Send_Command(dev->hfdcan, dev->tx_id, MOTOR_LK_CMD_REBOOT);
    break;
  case LK_TX_NONE:
  default:
    break;
  }
}

/* 每次推进只做一次状态转移与至多一帧发送：查状态 -> 有回包清错/使能，连超时重启。 */
static int Motor_LK_Recover_Step(motor_device_t *dev, lk_ctx_t *ctx,
                                 lk_tx_action_t *tx_action) {
  lk_recover_t *rc = &ctx->recover;
  const lk_recover_state_t state = rc->state;
  const uint32_t elapsed = DWT->CYCCNT - rc->request_cycle;
  const uint32_t cycles_per_ms = SystemCoreClock / 1000U;
  const uint8_t reply_timed_out =
      elapsed >= cycles_per_ms * MOTOR_LK_REPLY_TIMEOUT_MS;

  *tx_action = LK_TX_NONE;

  if (dev->enabled == 0U) {
    rc->state = LK_RECOVER_STOPPED;
    rc->no_reply_tries = 0U;
    rc->clear_tries = 0U;
    rc->enable_tries = 0U;
    rc->post_boot = 0U;
    ctx->status.reply_ready = 0U;
    dev->output = 0.0f;
    return 1;
  }

  switch (state) {
  case LK_RECOVER_IDLE:
  case LK_RECOVER_STOPPED:
    return 1;

  case LK_RECOVER_START:
    rc->no_reply_tries = 0U;
    rc->clear_tries = 0U;
    rc->enable_tries = 0U;
    rc->post_boot = 0U;
    dev->output = 0.0f;
    Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_STATUS);
    *tx_action = LK_TX_READ_STATUS;
    return 0;

  case LK_RECOVER_WAIT_STATUS:
    if (ctx->status.reply_ready != 0U) {
      rc->no_reply_tries = 0U;
      rc->post_boot = 0U;
      if (dev->data.Error != 0U) {
        rc->clear_tries = 1U;
        Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_CLEAR);
        *tx_action = LK_TX_CLEAR_ERROR;
        return 0;
      }
      *tx_action = Motor_LK_Resume_After_Clear(dev, ctx);
      return 0;
    }
    if (!reply_timed_out)
      return 0;
    *tx_action = Motor_LK_Handle_No_Reply(ctx);
    return 0;

  case LK_RECOVER_WAIT_CLEAR:
    if (ctx->status.reply_ready != 0U) {
      rc->no_reply_tries = 0U;
      rc->post_boot = 0U;
      if (dev->data.Error == 0U) {
        *tx_action = Motor_LK_Resume_After_Clear(dev, ctx);
        return 0;
      }
      if (rc->clear_tries < MOTOR_LK_RECOVER_TRIES) {
        ++rc->clear_tries;
        Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_CLEAR);
        *tx_action = LK_TX_CLEAR_ERROR;
        return 0;
      }
      /* 硬件异常未恢复前 0x9B 无法清零（见手册备注），先失能并退避后再重探。 */
      rc->clear_tries = 0U;
      rc->enable_tries = 0U;
      Motor_LK_Start_Wait(ctx, LK_RECOVER_HOLDOFF);
      *tx_action = LK_TX_DISABLE;
      return 0;
    }
    if (!reply_timed_out)
      return 0;
    *tx_action = Motor_LK_Handle_No_Reply(ctx);
    return 0;

  case LK_RECOVER_WAIT_ENABLE:
    if (elapsed >= cycles_per_ms * MOTOR_LK_ENABLE_SETTLE_MS) {
      rc->feedback_snapshot = dev->feedback_count;
      Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_FEEDBACK);
      *tx_action = LK_TX_ZERO_CURRENT;
    }
    return 0;

  case LK_RECOVER_WAIT_FEEDBACK:
    if (dev->feedback_count != rc->feedback_snapshot) {
      rc->state = LK_RECOVER_IDLE;
      rc->no_reply_tries = 0U;
      rc->clear_tries = 0U;
      rc->enable_tries = 0U;
      rc->post_boot = 0U;
      return 1;
    }
    if (!reply_timed_out)
      return 0;
    if (rc->enable_tries < MOTOR_LK_RECOVER_TRIES) {
      Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_STATUS);
      *tx_action = LK_TX_READ_STATUS;
      return 0;
    }
    rc->enable_tries = 0U;
    Motor_LK_Start_Wait(ctx, LK_RECOVER_HOLDOFF);
    *tx_action = LK_TX_DISABLE;
    return 0;

  case LK_RECOVER_WAIT_BOOT:
    if (elapsed >= cycles_per_ms * MOTOR_LK_BOOT_WAIT_MS) {
      rc->no_reply_tries = 0U;
      rc->clear_tries = 0U;
      rc->enable_tries = 0U;
      Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_STATUS);
      *tx_action = LK_TX_READ_STATUS;
    }
    return 0;

  case LK_RECOVER_HOLDOFF:
    if (elapsed >= cycles_per_ms * MOTOR_LK_HOLDOFF_MS) {
      rc->post_boot = 0U;
      rc->no_reply_tries = 0U;
      rc->clear_tries = 0U;
      rc->enable_tries = 0U;
      Motor_LK_Start_Wait(ctx, LK_RECOVER_WAIT_STATUS);
      *tx_action = LK_TX_READ_STATUS;
    }
    return 0;
  }

  rc->state = LK_RECOVER_START;
  return 0;
}

/* 短临界区只保护状态转移与时间快照，发帧放在临界区外避免持锁唤醒 CAN_TX。 */
static int Motor_LK_Ops_Recover(motor_device_t *dev) {
  if (dev == NULL || dev->ctx == NULL)
    return 1;
  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  lk_tx_action_t tx_action = LK_TX_NONE;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  int finished = Motor_LK_Recover_Step(dev, ctx, &tx_action);
  if (primask == 0U)
    __enable_irq();
  Motor_LK_Dispatch_Tx(dev, tx_action);
  return finished;
}

static int Motor_LK_Ops_OnLost(motor_device_t *dev, uint8_t notify_ready) {
  if (dev == NULL)
    return 1;
  if (notify_ready == 0U) {
    dev->data.If_Online = 0U;
    return 1;
  }
  return Motor_LK_Mark_Recovery_Pending(dev);
}

static const motor_ops_t s_lk_ops = {
    .enable = Motor_LK_Ops_Enable,
    .disable = Motor_LK_Ops_Disable,
    .clear = Motor_LK_Ops_Clear,
    .set_zero = motor_set_current_zero,
    .recover = Motor_LK_Ops_Recover,
    .on_lost = Motor_LK_Ops_OnLost,
    .storage_data = Motor_LK_Ops_StorageData,
    .set_value = Motor_LK_Ops_SetValue,
};

/* 监控任务记录失联并在发通知前封锁控制；已有恢复事务由恢复任务继续推进。 */
int Motor_LK_Mark_Recovery_Pending(motor_device_t *dev) {
  if (dev == NULL || dev->ops != &s_lk_ops || dev->ctx == NULL)
    return 0;

  lk_ctx_t *ctx = (lk_ctx_t *)dev->ctx;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  int pending = 0;
  const lk_recover_state_t state = ctx->recover.state;
  if (dev->online_rx_ping == 0U &&
      (state == LK_RECOVER_IDLE || state == LK_RECOVER_START ||
       state == LK_RECOVER_STOPPED)) {
    dev->data.If_Online = 0U;
    if (dev->enabled != 0U &&
        (state == LK_RECOVER_IDLE || state == LK_RECOVER_START)) {
      ctx->recover.state = LK_RECOVER_START;
      pending = 1;
    }
  }
  if (primask == 0U)
    __enable_irq();
  return pending;
}

/* 按型号初始化转矩换算和每台电机的私有恢复状态。 */
static int Motor_LK_Probe(motor_device_t *dev) {
  if (s_lk_ctx_used >= MOTOR_LK_CTX_MAX)
    return -1;

  lk_ctx_t *ctx = &s_lk_ctx[s_lk_ctx_used++];
  ctx->base.dev = dev;
  ctx->base.drv = dev->driver;
  if (dev->type_id == MOTOR_TYPE_LK_MG4010E) {
    /* 收 N·m，按 MOTOR_LK_MG4010E_T_MAX 限幅，满量程换成原始值 ±2048 */
    ctx->current_max = MOTOR_LK_MG4010E_T_MAX;
    ctx->raw_per_unit = MOTOR_LK_MG4010E_RAW_MAX / MOTOR_LK_MG4010E_T_MAX;
  } else {
    /* 指令直接是协议原始值，按 int16 满量程限幅 */
    ctx->current_max = (float)MOTOR_LK_CURRENT_MAX;
    ctx->raw_per_unit = 1.0f;
  }
  ctx->status = (lk_status_t){0};
  ctx->recover = (lk_recover_t){0};

  dev->output_is_torque_nm = dev->type_id == MOTOR_TYPE_LK_MG4010E;
  dev->ctx = (motor_ctx_t *)ctx;
  dev->channel = 0;

  return 0;
}

/*===| 每种型号一个驱动 ===|*/
motor_driver_t Motor_LK_MG6010_Driver = {
    .name = "lingkong_mg6010",
    .type_id = MOTOR_TYPE_LK_MG6010,
    .ops = &s_lk_ops,
    .probe = Motor_LK_Probe,
    .remove = NULL,
    .next = NULL,
};

motor_driver_t Motor_LK_MG8010_Driver = {
    .name = "lingkong_mg8010",
    .type_id = MOTOR_TYPE_LK_MG8010,
    .ops = &s_lk_ops,
    .probe = Motor_LK_Probe,
    .remove = NULL,
    .next = NULL,
};

motor_driver_t Motor_LK_MG4010E_Driver = {
    .name = "lingkong_mg4010e",
    .type_id = MOTOR_TYPE_LK_MG4010E,
    .err_lost_limit = 4U, /* MG4010E 2ms 收发，连续 4 次 5ms 轮询（约 20ms）判失联 */
    .ops = &s_lk_ops,
    .probe = Motor_LK_Probe,
    .remove = NULL,
    .next = NULL,
};

/**
 * @brief 注册本文件支持的全部凌空驱动
 */
int Motor_LINGKONG_Register(void) {
  int ret = 0;

  ret |= motor_driver_register(&Motor_LK_MG6010_Driver);
  ret |= motor_driver_register(&Motor_LK_MG8010_Driver);
  ret |= motor_driver_register(&Motor_LK_MG4010E_Driver);

  return ret;
}

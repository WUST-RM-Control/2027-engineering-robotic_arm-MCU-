//=====================================================================================
//                    Remote_Control[遥控器数据解包]
//      解析遥控器的数据，得到遥控器各个通道状态和键鼠信息，供RoboControl使用
//=====================================================================================

#include "Remote_Control.h"
#include "CRC8_CRC16.h"
#include "comm_os.h"

/* 主遥控源（USART1 SBUS）活跃保持窗：在此时间内忽略图传 0xA9 0x53 覆盖 */
#define REMOTE_SBUS_HOLD_MS 200U

/*===| 遥控器数据结构体 |===*/
remote_rawdata_t remote_rawdata;
Remote_StructTypeDef Remote;
Remote_StructTypeDef Remote_Last;

static uint8_t s_sbus_seen = 0U;
static uint32_t s_sbus_last_ms = 0U;
static volatile remote_source_t s_active_remote_src = REMOTE_SRC_NONE;

static float remote_apply_deadband(float val) {
  if (val > 0.1f) {
    return (val - 0.1f) / 0.9f;
  }
  if (val < -0.1f) {
    return (val + 0.1f) / 0.9f;
  }
  return 0.0f;
}

static void remote_decode_sbus_to_snapshot(const uint8_t *DataBuff,
                                           Remote_StructTypeDef *out) {
  memset(out, 0, sizeof(*out));
  out->If_Remote_Connect = 1U;
  out->Remote_GetData_Ticker = 0U;

  int32_t ch0 = (int32_t)((DataBuff[0] | (DataBuff[1] << 8)) & 0x07FF);
  int32_t ch1 = (int32_t)(((DataBuff[1] >> 3) | (DataBuff[2] << 5)) & 0x07FF);
  int32_t ch2 =
      (int32_t)(((DataBuff[2] >> 6) | (DataBuff[3] << 2) | (DataBuff[4] << 10)) &
                0x07FF);
  int32_t ch3 = (int32_t)(((DataBuff[4] >> 1) | (DataBuff[5] << 7)) & 0x07FF);
  int32_t wheel_raw = (int32_t)(DataBuff[16] | (DataBuff[17] << 8));

  float right_x = (float)(ch0 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
  float right_y = (float)(ch1 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
  float left_x = (float)(ch2 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
  float left_y = (float)(ch3 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
  float wheel = -(float)(wheel_raw - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;

  uint8_t s1 = ((DataBuff[5] >> 4) & 0x000CU) >> 2;
  uint8_t s2 = ((DataBuff[5] >> 4) & 0x0003U);

  int16_t mouse_x = (int16_t)(DataBuff[6] | (DataBuff[7] << 8));
  int16_t mouse_y = (int16_t)(DataBuff[8] | (DataBuff[9] << 8));
  int16_t mouse_z = (int16_t)(DataBuff[10] | (DataBuff[11] << 8));

  /* 摇杆死区与线性重映射（与 dt7 一致） */
  out->Right_X = remote_apply_deadband(right_x);
  out->Right_Y = remote_apply_deadband(right_y);
  out->Left_X = remote_apply_deadband(left_x);
  out->Left_Y = remote_apply_deadband(left_y);
  out->Wheel = wheel;

  /* S1: 1=上 3=中 2=下 → Mode C/N/S；异常值兜底停机档 C */
  if (s1 == 1U) {
    out->Mode = Remote_Mode_C;
  } else if (s1 == 3U) {
    out->Mode = Remote_Mode_N;
  } else if (s1 == 2U) {
    out->Mode = Remote_Mode_S;
  } else {
    out->Mode = Remote_Mode_C;
  }

  out->Pause = 0U;
  out->Custom_L = (s2 == 2U) ? 1U : 0U;
  out->Custom_R = 0U;
  out->Trigger = (s2 == 1U) ? 1U : 0U;

  out->Mouse_Vx = mouse_x / 32.0f;
  out->Mouse_Vy = mouse_y / 32.0f;
  out->Mouse_Vz = mouse_z / 32.0f;
  out->Mouse_L = DataBuff[12];
  out->Mouse_M = 0U;
  out->Mouse_R = DataBuff[13];

  out->Keyboard_W = !!(DataBuff[14] & 0x01U);
  out->Keyboard_S = !!(DataBuff[14] & 0x02U);
  out->Keyboard_A = !!(DataBuff[14] & 0x04U);
  out->Keyboard_D = !!(DataBuff[14] & 0x08U);
  out->Keyboard_Shift = !!(DataBuff[14] & 0x10U);
  out->Keyboard_Ctrl = !!(DataBuff[14] & 0x20U);
  out->Keyboard_Q = !!(DataBuff[14] & 0x40U);
  out->Keyboard_E = !!(DataBuff[14] & 0x80U);
  out->Keyboard_R = !!(DataBuff[15] & 0x01U);
  out->Keyboard_F = !!(DataBuff[15] & 0x02U);
  out->Keyboard_G = !!(DataBuff[15] & 0x04U);
  out->Keyboard_Z = !!(DataBuff[15] & 0x08U);
  out->Keyboard_X = !!(DataBuff[15] & 0x10U);
  out->Keyboard_C = !!(DataBuff[15] & 0x20U);
  out->Keyboard_V = !!(DataBuff[15] & 0x40U);
  out->Keyboard_B = !!(DataBuff[15] & 0x80U);

  out->If_Remote_Data_New = 1U;
}

static void remote_commit_snapshot(const Remote_StructTypeDef *snapshot) {
  uint32_t primask = comm_os_irq_save();
  memcpy(&Remote, snapshot, sizeof(Remote));
  comm_os_irq_restore(primask);
}

/**
 * @brief 遥控串口接收中断回调函数（21 字节 VT13 协议保留入口）
 */
void Remote_Rx_CallBack(uint8_t *DataBuff) {
  if (DataBuff == NULL) {
    return;
  }
  if (verify_CRC16_check_sum(DataBuff, 21) == TRUE) {
    remote_rawdata_t raw;
    Remote_StructTypeDef snapshot;

    memcpy(&raw, DataBuff, sizeof(raw));
    memset(&snapshot, 0, sizeof(snapshot));

    snapshot.If_Remote_Connect = 1U;
    snapshot.Remote_GetData_Ticker = 0U;
    snapshot.If_Remote_Data_New = 1U;

    snapshot.Right_X =
        (float)((int32_t)raw.ch_0 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
    snapshot.Right_Y =
        (float)((int32_t)raw.ch_1 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
    snapshot.Left_Y =
        (float)((int32_t)raw.ch_2 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
    snapshot.Left_X =
        (float)((int32_t)raw.ch_3 - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
    snapshot.Mode = raw.mode_sw;
    snapshot.Pause = raw.pause;
    snapshot.Custom_L = raw.fn_1;
    snapshot.Custom_R = raw.fn_2;
    snapshot.Wheel =
        (float)((int32_t)raw.wheel - (int32_t)Remote_CH_VALUE_OFFSET) / 660.0f;
    snapshot.Trigger = raw.trigger;

    snapshot.Mouse_Vx = raw.mouse_x / 32.0f;
    snapshot.Mouse_Vy = raw.mouse_y / 32.0f;
    snapshot.Mouse_Vz = raw.mouse_z / 32.0f;
    snapshot.Mouse_L = raw.mouse_left;
    snapshot.Mouse_M = raw.mouse_middle;
    snapshot.Mouse_R = raw.mouse_right;

    snapshot.Keyboard_W = !!(raw.key1 & 0x01U);
    snapshot.Keyboard_S = !!(raw.key1 & 0x02U);
    snapshot.Keyboard_A = !!(raw.key1 & 0x04U);
    snapshot.Keyboard_D = !!(raw.key1 & 0x08U);
    snapshot.Keyboard_Shift = !!(raw.key1 & 0x10U);
    snapshot.Keyboard_Ctrl = !!(raw.key1 & 0x20U);
    snapshot.Keyboard_Q = !!(raw.key1 & 0x40U);
    snapshot.Keyboard_E = !!(raw.key1 & 0x80U);
    snapshot.Keyboard_R = !!(raw.key2 & 0x01U);
    snapshot.Keyboard_F = !!(raw.key2 & 0x02U);
    snapshot.Keyboard_G = !!(raw.key2 & 0x04U);
    snapshot.Keyboard_Z = !!(raw.key2 & 0x08U);
    snapshot.Keyboard_X = !!(raw.key2 & 0x10U);
    snapshot.Keyboard_C = !!(raw.key2 & 0x20U);
    snapshot.Keyboard_V = !!(raw.key2 & 0x40U);
    snapshot.Keyboard_B = !!(raw.key2 & 0x80U);

    uint32_t primask = comm_os_irq_save();
    remote_rawdata = raw;
    memcpy(&Remote, &snapshot, sizeof(Remote));
    comm_os_irq_restore(primask);
  }
}

static void remote_clear_locked(uint16_t ticker) {
  memset(&Remote, 0, sizeof(Remote));
  Remote.Remote_GetData_Ticker = ticker;
  Remote.If_Remote_Connect = 0U;
  Remote.Mode = Remote_Mode_C;
  s_active_remote_src = REMOTE_SRC_NONE;
  s_sbus_seen = 0U;
}

/**
 * @brief 断链清理：把遥控数据清成"未连接、C 档（停机）、无任何输入"
 */
void Remote_Clear(void) {
  uint32_t primask = comm_os_irq_save();

  uint16_t ticker = Remote.Remote_GetData_Ticker;
  if (ticker != 0U) {
    remote_clear_locked(ticker);
  }

  comm_os_irq_restore(primask);
}

uint8_t Remote_Watchdog_Step(uint16_t timeout_ticks) {
  uint32_t primask = comm_os_irq_save();

  if (Remote.Remote_GetData_Ticker < timeout_ticks) {
    Remote.Remote_GetData_Ticker++;
  }
  uint8_t timed_out =
      (Remote.Remote_GetData_Ticker >= timeout_ticks) ? 1U : 0U;
  if (timed_out != 0U) {
    remote_clear_locked(Remote.Remote_GetData_Ticker);
  }

  comm_os_irq_restore(primask);
  return timed_out;
}

/* 记录上一次值，用于消抖 (建议 50ms 以上触发一次) */
void Remote_Save_Last_Data(void) {
  Remote_Last.If_Remote_Data_New = 1;
  while (Remote_Last.If_Remote_Data_New == 1) {
    osDelay(1);
  }
  uint32_t primask = comm_os_irq_save();
  memcpy(&Remote_Last, &Remote, sizeof(Remote_StructTypeDef));
  comm_os_irq_restore(primask);
}

int Remote_Validate_SBUS_18B(const uint8_t *DataBuff) {
  if (DataBuff == NULL) {
    return 0;
  }

  uint16_t ch0 = (uint16_t)(DataBuff[0] | (DataBuff[1] << 8)) & 0x07FFU;
  uint16_t ch1 = (uint16_t)((DataBuff[1] >> 3) | (DataBuff[2] << 5)) & 0x07FFU;
  uint16_t ch2 =
      (uint16_t)((DataBuff[2] >> 6) | (DataBuff[3] << 2) | (DataBuff[4] << 10)) &
      0x07FFU;
  uint16_t ch3 = (uint16_t)((DataBuff[4] >> 1) | (DataBuff[5] << 7)) & 0x07FFU;
  uint8_t s1 = (uint8_t)(((DataBuff[5] >> 4) & 0x0CU) >> 2);
  uint8_t s2 = (uint8_t)((DataBuff[5] >> 4) & 0x03U);
  uint16_t wheel = (uint16_t)(DataBuff[16] | (DataBuff[17] << 8));

  if (s1 == 0U || s2 == 0U) {
    return 0;
  }
  if (ch0 < 200U || ch0 > 1850U || ch1 < 200U || ch1 > 1850U ||
      ch2 < 200U || ch2 > 1850U || ch3 < 200U || ch3 > 1850U) {
    return 0;
  }
  if (DataBuff[12] > 1U || DataBuff[13] > 1U || wheel > 2047U) {
    return 0;
  }
  return 1;
}

void Remote_Rx_Commit_SBUS_Source(const uint8_t *DataBuff,
                                  remote_source_t src, uint32_t now_ms) {
  if (DataBuff == NULL) {
    return;
  }

  if (src == REMOTE_SRC_SBUS) {
    s_sbus_seen = 1U;
    s_sbus_last_ms = now_ms;
    s_active_remote_src = REMOTE_SRC_SBUS;
  } else if (src == REMOTE_SRC_IMAGELINK) {
    /* 主源 SBUS 在 200ms 内持续活跃时，忽略图传备源以免两路互踩 */
    if (s_sbus_seen != 0U) {
      if ((uint32_t)(now_ms - s_sbus_last_ms) < REMOTE_SBUS_HOLD_MS) {
        return;
      }
      s_sbus_seen = 0U;
    }
    s_active_remote_src = REMOTE_SRC_IMAGELINK;
  }

  Remote_StructTypeDef snapshot;
  remote_decode_sbus_to_snapshot(DataBuff, &snapshot);
  remote_commit_snapshot(&snapshot);
}

remote_source_t Remote_Get_Active_Source(void) { return s_active_remote_src; }

/**
 * @brief DT7/DR16 通道位域解包，原子提交到 Remote（兼容旧入口）
 */
void Remote_GetData_SBUS(uint8_t *DataBuff) {
  if (DataBuff == NULL) {
    return;
  }
  Remote_StructTypeDef snapshot;
  remote_decode_sbus_to_snapshot(DataBuff, &snapshot);
  remote_commit_snapshot(&snapshot);
}

/**
 * @brief DT7/DR16(SBUS口/图传)接收回调（兼容旧入口）
 */
void Remote_Rx_CallBack_SBUS(uint8_t *DataBuff) {
  Remote_GetData_SBUS(DataBuff);
}

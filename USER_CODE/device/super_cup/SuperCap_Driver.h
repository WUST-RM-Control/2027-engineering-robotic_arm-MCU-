#ifndef __SuperCap_Driver__
#define __SuperCap_Driver__

#include "fdcan.h"
#include <stdint.h>

#define CAP_CAN_RX_ID 0x031U
#define CAP_CAN_TX_ID 0x030U

/*===| 超电控制报文结构体定义 |===*/
typedef __PACKED_STRUCT {
  uint8_t Enable_Flag;       /* 超电使能开关 */
  uint8_t Power_Buff_Energy; /* 缓冲区剩余能量[J] */
  uint8_t Max_Referee_P;     /* 裁判系统功率限制[W] */
} SuperCap_Control_Data_StructTypedef;

/*===| 超电反馈报文结构体定义 |===*/
typedef __PACKED_STRUCT {
  uint8_t State;            /* 超电开关状态 */
  uint16_t SuperCap_V_x100; /* 电容组电压 x100 [V] */
  uint16_t Referee_P_x10;   /* 裁判系统功率 x10 [W] */
  uint16_t Chassis_P_x10;   /* 底盘功率 x10 [W] */
  uint8_t None;
} SuperCap_FeedBack_Data_StructTypedef;

/*===| 解耦后的超电物理量快照（SI 单位，与上层业务无耦合） |===*/
typedef struct {
  uint8_t state;
  float cap_voltage_v;
  float referee_power_w;
  float chassis_power_w;
  volatile uint8_t online_rx_ping; /* 供 error_core 一次性消费 */
  volatile uint8_t if_online;      /* 持续在线状态 */
} supercap_feedback_t;

typedef void (*supercap_rx_cb_t)(const supercap_feedback_t *fb, void *user_ctx);

typedef struct {
  FDCAN_HandleTypeDef *hfdcan;
  uint16_t tx_id;
  uint16_t rx_id;
  supercap_feedback_t feedback;
  supercap_rx_cb_t on_feedback;
  void *user_ctx;
} supercap_device_t;

int SuperCap_Init(supercap_device_t *dev, FDCAN_HandleTypeDef *hfdcan,
                  uint16_t tx_id, uint16_t rx_id);

void SuperCap_SetFeedbackCallback(supercap_device_t *dev, supercap_rx_cb_t cb,
                                  void *user_ctx);

int SuperCap_SendControl(const supercap_device_t *dev, uint8_t enable,
                         uint16_t power_limit_w, uint16_t buffer_energy_j);

int SuperCap_UnpackData(supercap_device_t *dev, const uint8_t *data);

void SuperCap_OnLost(supercap_device_t *dev);

#endif

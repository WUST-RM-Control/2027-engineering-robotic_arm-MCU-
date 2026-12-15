//=====================================================================================
//                                  SuperCap_Driver[超电驱动]
//
//      纯设备层驱动：仅依赖 CAN_Driver 与显式设备配置，不直接引用 RoboControl /
//      Referee_Unpack 等业务全局变量；状态反馈通过快照结构体或回调上送。
//=====================================================================================

#include "SuperCap_Driver.h"
#include "CAN_Driver.h"
#include <stddef.h>
#include <string.h>

int SuperCap_Init(supercap_device_t *dev, FDCAN_HandleTypeDef *hfdcan,
                  uint16_t tx_id, uint16_t rx_id) {
  if (dev == NULL || hfdcan == NULL) {
    return -1;
  }

  memset(dev, 0, sizeof(*dev));
  dev->hfdcan = hfdcan;
  dev->tx_id = tx_id;
  dev->rx_id = rx_id;
  return 0;
}

void SuperCap_SetFeedbackCallback(supercap_device_t *dev, supercap_rx_cb_t cb,
                                  void *user_ctx) {
  if (dev == NULL) {
    return;
  }
  dev->on_feedback = cb;
  dev->user_ctx = user_ctx;
}

int SuperCap_SendControl(const supercap_device_t *dev, uint8_t enable,
                         uint16_t power_limit_w, uint16_t buffer_energy_j) {
  if (dev == NULL || dev->hfdcan == NULL) {
    return -1;
  }

  SuperCap_Control_Data_StructTypedef tx_pkt = {0};
  /* 无有效裁判功率上限时强制关断超电输出 */
  tx_pkt.Enable_Flag = (power_limit_w == 0U) ? 0U : (enable != 0U ? 1U : 0U);
  tx_pkt.Power_Buff_Energy =
      (buffer_energy_j > 255U) ? 255U : (uint8_t)buffer_energy_j;
  tx_pkt.Max_Referee_P =
      (power_limit_w > 255U) ? 255U : (uint8_t)power_limit_w;

  CAN_Send_Data(dev->hfdcan, dev->tx_id, (uint8_t *)&tx_pkt);
  return 0;
}

int SuperCap_UnpackData(supercap_device_t *dev, const uint8_t *data) {
  if (dev == NULL || data == NULL) {
    return -1;
  }

  SuperCap_FeedBack_Data_StructTypedef raw = {0};
  memcpy(&raw, data, sizeof(raw));

  dev->feedback.state = raw.State;
  dev->feedback.cap_voltage_v = (float)raw.SuperCap_V_x100 * 0.01f;
  dev->feedback.referee_power_w = (float)raw.Referee_P_x10 * 0.1f;
  dev->feedback.chassis_power_w = (float)raw.Chassis_P_x10 * 0.1f;
  dev->feedback.online_rx_ping = 1U;
  dev->feedback.if_online = 1U;

  if (dev->on_feedback != NULL) {
    dev->on_feedback(&dev->feedback, dev->user_ctx);
  }
  return 0;
}

void SuperCap_OnLost(supercap_device_t *dev) {
  if (dev != NULL) {
    dev->feedback.if_online = 0U;
  }
}

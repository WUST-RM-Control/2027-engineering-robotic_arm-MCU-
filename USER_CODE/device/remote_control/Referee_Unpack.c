//=====================================================================================
//                    Referee_Unpack[裁判系统数据解包]
//        解析裁判系统的数据，得到状态数据
//
//        Game_State;              //比赛阶段
//        Game_Event;              //比赛事件
//        Robo_State;              //机器人状态
//        Robo_HP;                 //全场机器人血量
//        Robo_Position;           //机器人位置
//        Robo_Buff;               //机器人增益
//        Robo_HurtData;           //受伤数据
//        Robo_PowerHeatData;      //功率和热量情况
//        Robo_ShootData;          //发射机构数据
//        Robo_BulletRemain;       //剩余弹量
//=====================================================================================

#include "Referee_Unpack.h"
#include "CRC8_CRC16.h"
#include "Remote_Control.h"
#include "comm_core.h"
#include "comm_os.h"

Referee_Package_Header_StructTypedef Referee_Package_Header; //包头
Referee_PackData_StructTypedef Referee_PackData;             //包体

Game_State_StructTypedef Game_State; //比赛阶段
Game_Event_StructTypedef Game_Event; //比赛事件

Robo_State_StructTypedef Robo_State;       //机器人状态
Robo_HP_StructTypedef Robo_HP;             //全场机器人血量
Robo_Position_StructTypedef Robo_Position; //机器人位置
Robo_Buff_StructTypedef Robo_Buff;         //机器人增益
Robo_HurtData_StructTypedef Robo_HurtData; //受伤数据

Robo_PowerHeatData_StructTypedef Robo_PowerHeatData; //功率和热量情况
Robo_ShootData_StructTypedef Robo_ShootData;         //发射机构数据
Robo_BulletRemain_StructTypedef Robo_BulletRemain;   //剩余弹量

Keyboard_Mouse_StructTypedef Keyboard_Mouse_Struct;           //键鼠数据
Customer_Controller_StructTypedef Customer_Controller_Struct; //自定义控制器数据

uint8_t a_b_c = 0;

typedef struct {
  uint16_t cmd_id;
  void *dst;
  uint16_t size;
} referee_dispatch_entry_t;

static const referee_dispatch_entry_t s_referee_dispatch[] = {
    {GAME_STATE_CMD_ID, &Game_State, sizeof(Game_State)},
    {FIELD_EVENTS_CMD_ID, &Game_Event, sizeof(Game_Event)},
    {GAME_ROBOT_HP_CMD_ID, &Robo_HP, sizeof(Robo_HP)},
    {ROBOT_STATE_CMD_ID, &Robo_State, sizeof(Robo_State)},
    {POWER_HEAT_DATA_CMD_ID, &Robo_PowerHeatData, sizeof(Robo_PowerHeatData)},
    {ROBOT_POS_CMD_ID, &Robo_Position, sizeof(Robo_Position)},
    {BUFF_MUSK_CMD_ID, &Robo_Buff, sizeof(Robo_Buff)},
    {ROBOT_HURT_CMD_ID, &Robo_HurtData, sizeof(Robo_HurtData)},
    {SHOOT_DATA_CMD_ID, &Robo_ShootData, sizeof(Robo_ShootData)},
    {BULLET_REMAINING_CMD_ID, &Robo_BulletRemain, sizeof(Robo_BulletRemain)},
};

static const referee_dispatch_entry_t s_imagelink_dispatch[] = {
    {Customer_Controller_CMD_ID, &Customer_Controller_Struct,
     sizeof(Customer_Controller_Struct)},
    {ImageLink_CMD_ID, &Keyboard_Mouse_Struct, sizeof(Keyboard_Mouse_Struct)},
};

static void referee_apply_table(const referee_dispatch_entry_t *table,
                                size_t table_len, uint16_t cmd_id,
                                const uint8_t *payload, uint16_t payload_len) {
  if (payload == NULL) {
    return;
  }
  for (size_t i = 0U; i < table_len; i++) {
    if (table[i].cmd_id == cmd_id) {
      if (payload_len >= table[i].size) {
        uint32_t primask = comm_os_irq_save();
        memcpy(table[i].dst, payload, table[i].size);
        comm_os_irq_restore(primask);
      }
      return;
    }
  }
}

void Referee_ApplyPayload(uint16_t cmd_id, const uint8_t *payload,
                          uint16_t payload_len) {
  referee_apply_table(s_referee_dispatch,
                      sizeof(s_referee_dispatch) /
                          sizeof(s_referee_dispatch[0]),
                      cmd_id, payload, payload_len);
}

void ImageLink_ApplyPayload(uint16_t cmd_id, const uint8_t *payload,
                            uint16_t payload_len) {
  referee_apply_table(s_imagelink_dispatch,
                      sizeof(s_imagelink_dispatch) /
                          sizeof(s_imagelink_dispatch[0]),
                      cmd_id, payload, payload_len);
}

/**
 * @brief 裁判系统数据初始化
 */
void Referee_Data_Init(void) {
  uint32_t primask = comm_os_irq_save();
  memset(&Referee_Package_Header, 0,
         sizeof(Referee_Package_Header_StructTypedef));
  memset(&Referee_PackData, 0, sizeof(Referee_PackData_StructTypedef));
  memset(&Game_State, 0, sizeof(Game_State_StructTypedef));
  memset(&Game_Event, 0, sizeof(Game_Event_StructTypedef));
  memset(&Robo_State, 0, sizeof(Robo_State_StructTypedef));
  memset(&Robo_HP, 0, sizeof(Robo_HP_StructTypedef));
  memset(&Robo_Position, 0, sizeof(Robo_Position_StructTypedef));
  memset(&Robo_Buff, 0, sizeof(Robo_Buff_StructTypedef));
  memset(&Robo_HurtData, 0, sizeof(Robo_HurtData_StructTypedef));
  memset(&Robo_PowerHeatData, 0, sizeof(Robo_PowerHeatData_StructTypedef));
  memset(&Robo_ShootData, 0, sizeof(Robo_ShootData_StructTypedef));
  memset(&Robo_BulletRemain, 0, sizeof(Robo_BulletRemain_StructTypedef));
  memset(&Keyboard_Mouse_Struct, 0, sizeof(Keyboard_Mouse_StructTypedef));
  memset(&Customer_Controller_Struct, 0,
         sizeof(Customer_Controller_StructTypedef));

  Robo_PowerHeatData.buffer_energy = 55U; //在裁判系统断开连接时可操控
  Robo_State.chassis_power_limit = 120U;
  Robo_State.shooter_barrel_heat_limit = 1000U;
  comm_os_irq_restore(primask);
}

/**
 * @brief 裁判系统整帧解包兼容入口（已消除递归与 1 字节长度截断）
 */
void Referee_Data_Unpack(uint8_t *frame) {
  uint16_t offset = 0U;
  for (uint8_t n = 0U; n < 8U && frame != NULL && frame[offset] == 0xA5U; n++) {
    if (verify_CRC8_check_sum(frame + offset, LEN_HEADER) != TRUE) {
      break;
    }
    uint16_t data_len = (uint16_t)frame[offset + DATA_LENGTH] |
                        ((uint16_t)frame[offset + DATA_LENGTH + 1U] << 8);
    if (data_len > 256U) {
      break;
    }
    uint16_t total_len =
        (uint16_t)(data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL);
    if (verify_CRC16_check_sum(frame + offset, total_len) != TRUE) {
      break;
    }
    uint16_t cmd_id = (uint16_t)frame[offset + CMD_ID_Offset] |
                      ((uint16_t)frame[offset + CMD_ID_Offset + 1U] << 8);
    Referee_ApplyPayload(cmd_id, frame + offset + DATA_Offset, data_len);
    offset = (uint16_t)(offset + total_len);
  }
}

/**
 * @brief 图传整帧解包兼容入口（已消除递归与 1 字节长度截断）
 */
void ImageLink_Data_Unpack(uint8_t *frame) {
  uint16_t offset = 0U;
  for (uint8_t n = 0U; n < 8U && frame != NULL; n++) {
    a_b_c = frame[offset];
    if (frame[offset] == 0xA5U) {
      if (verify_CRC8_check_sum(frame + offset, LEN_HEADER) != TRUE) {
        break;
      }
      uint16_t data_len = (uint16_t)frame[offset + DATA_LENGTH] |
                          ((uint16_t)frame[offset + DATA_LENGTH + 1U] << 8);
      if (data_len > 256U) {
        break;
      }
      uint16_t total_len =
          (uint16_t)(data_len + LEN_HEADER + LEN_CMDID + LEN_TAIL);
      if (verify_CRC16_check_sum(frame + offset, total_len) != TRUE) {
        break;
      }
      uint16_t cmd_id = (uint16_t)frame[offset + CMD_ID_Offset] |
                        ((uint16_t)frame[offset + CMD_ID_Offset + 1U] << 8);
      ImageLink_ApplyPayload(cmd_id, frame + offset + DATA_Offset, data_len);
      offset = (uint16_t)(offset + total_len);
    } else if (frame[offset] == 0xA9U && frame[offset + 1U] == 0x53U) {
      if (Remote_Validate_SBUS_18B(frame + offset + 2U)) {
        Remote_Rx_Commit_SBUS_Source(frame + offset + 2U, REMOTE_SRC_IMAGELINK,
                                     comm_os_get_ms());
      }
      offset = (uint16_t)(offset + 20U);
    } else {
      break;
    }
  }
}

/**
 * @brief 自定义控制器发送自定义控制器数据（经 comm_send 非阻塞入队走 DMA 发送）
 */
void Custom_Controler_Send(UART_HandleTypeDef *huart, uint8_t *Data,
                           uint16_t Data_Length) {
  if (huart == NULL || Data == NULL || Data_Length == 0U ||
      Data_Length > CONTROLER_DATA_LENGTH) {
    return;
  }

  static uint8_t s_ctrl_seq = 0U;
  uint32_t primask = comm_os_irq_save();
  uint8_t seq = ++s_ctrl_seq;
  comm_os_irq_restore(primask);

  uint8_t frame[DATA_FRAME_LENGTH];
  frame[0] = HEADER_SOF;
  frame[1] = (uint8_t)(Data_Length & 0xFFU);
  frame[2] = (uint8_t)((Data_Length >> 8) & 0xFFU);
  frame[3] = seq;
  append_CRC8_check_sum(frame, LEN_HEADER);

  frame[5] = (uint8_t)((uint16_t)Customer_Controller_CMD_ID & 0xFFU);
  frame[6] = (uint8_t)(((uint16_t)Customer_Controller_CMD_ID >> 8) & 0xFFU);
  memcpy(&frame[LEN_HEADER + LEN_CMDID], Data, Data_Length);

  uint16_t total_len =
      (uint16_t)(LEN_HEADER + LEN_CMDID + Data_Length + LEN_TAIL);
  append_CRC16_check_sum(frame, total_len);

  comm_port_t *port = comm_find_port_by_hw(huart);
  if (port != NULL) {
    (void)comm_send(port, frame, total_len);
  }
}

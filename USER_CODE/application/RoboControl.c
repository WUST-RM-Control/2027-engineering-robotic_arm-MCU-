//====================================================================================
//                           RoboControl[机器状态控制]
//      根据操控意愿把遥控器数据处理成机器人
//      整体[RoboEnable,Vx,Vy,Wz,Yaw,Pitch等],各个模块[Gimbal,Shoot,Chassis等]的状态,
//      各个模块再根据状态执行相应的功能
//      其中包括状态设置，冲突处理，错误检测与处理等
//
//      机器人状态结构体：RoboControl_Struct
//====================================================================================

#include "RoboControl.h"
#include "Aim.h"
#include "Buzzer_init.h"
#include "INS.h"
#include "Motor_DM_read.h"
#include "Remote_Control.h"
#include "SuperCap_Driver.h"
#include "joint_diag_log.h"
#include "math.h"
#include "motor_init.h"

#define Yaw_speed 110.0f
#define Pitch1_speed 110.0f
#define Pitch2_speed 110.0f
#define J4_speed 110.0f
#define J5_speed 110.0f
#define J6_speed 110.0f
#define J7_speed 110.0f

/* 遥控任务跟踪 Trigger 电平，切回普通控制时只接受新的上升沿。 */
static uint8_t s_clap_trigger_last;

static float Robo_Clap_Angle_Rad(void) {
  return Gimbal_Control_Struct.Clap.dev->data.Total_Angle_Rad;
}

static void Robo_Clap_Set_Open(uint8_t open) {
  RoboControl_Struct.clap_flag = open != 0U ? 1U : 0U;
  RoboControl_Struct.Robo_Target_Clap =
      open != 0U ? GIMBAL_CLAP_OPEN_RAD : GIMBAL_CLAP_CLOSE_RAD;
}

/* 已迁移混合 MIT 的关节由下游 Trajectory_occurs + FIR
   规划参考轨迹，此处直接交付终点； 未迁移关节保留 Acc_Slow 限速斜坡。 */
static inline void Robo_Move_Target_Axis(uint8_t use_mit, float goal,
                                         float *target, float speed, float dt) {
  if (target == NULL)
    return;
  if (use_mit != 0U) {
    *target = goal;
  } else {
    Acc_Slow(goal, target, speed, dt);
  }
}

static void Robo_Limit_Arm_Targets(void);

uint16_t robo_stop = 0;

/*===| 机器人整体状态数据结构体 |===*/
RoboControl_StructTypeDef RoboControl_Struct = {0};

void RoboControl_UpdateSuperCapFeedback(uint8_t *data) {
  SuperCap_Unpack_Data(data);
  RoboControl_Struct.SuperCap_V =
      SuperCap_FeedBack_Data.SuperCap_V_x100 / 100.0f;
  RoboControl_Struct.Referee_P = SuperCap_FeedBack_Data.Referee_P_x10 / 10.0f;
  RoboControl_Struct.Chassis_P = SuperCap_FeedBack_Data.Chassis_P_x10 / 10.0f;
}

/*===| 计算Wz的PID结构体 |===*/
PID_Struct_TypeDef RoboGimbal_Wz_PID_Struct = {0};

/*===| 自定义控制器数据 |===*/
typedef __PACKED_STRUCT {
  int32_t Rotary_Position;
  float Joy_X;
  float Joy_Y;
  int16_t Angle[7];
  uint8_t K1;
  uint8_t K2;
  uint8_t Encoder_Button;
  uint8_t Joy_Button;
}
CustomerData_StrDef;
CustomerData_StrDef CustomerData;
CustomerData_StrDef CustomerData_Last;

uint32_t Robo_Task_DWT_Count;
float Robo_Task_Dt;

/* 通信解包任务发布 Remote，遥控任务在这里选择控制入口。 */
volatile uint32_t Remote_Task_DWT_Count = 0;
void Remote_Rx_Task(void *argument) {
  /*===| 默认模块状态 |===*/
  RoboControl_Struct.Chassis_State = Chassis_STATIC;
  RoboControl_Struct.Shoot_State = Shoot_State_Off;
  RoboControl_Struct.Gimbal_State = Gimbal_State_Normal;
  RoboControl_Struct.Chassis_Speed_Level = 3;
  RoboControl_Struct.SuperCap_State = 0;
  RoboControl_Struct.En_MODE_Flag_2 = 0;
  RoboControl_Struct.En_MODE_Flag_3 = 0;
  RoboControl_Struct.number = 50;
  RoboControl_Struct.Robo_Target_Camera_X = (0) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_Yaw = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_Pitch1 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_Pitch2 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_J4 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_J5 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_J6 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_J7 = (0.0f) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_Clap = GIMBAL_CLAP_OPEN_RAD;
  RoboControl_Struct.Robo_Target_Yaw_Last = RoboControl_Struct.Robo_Target_Yaw;
  RoboControl_Struct.Robo_Target_Pitch1_Last =
      RoboControl_Struct.Robo_Target_Pitch1;
  RoboControl_Struct.Robo_Target_Pitch2_Last =
      RoboControl_Struct.Robo_Target_Pitch2;
  RoboControl_Struct.Robo_Target_J4_Last = RoboControl_Struct.Robo_Target_J4;
  RoboControl_Struct.Robo_Target_J5_Last = RoboControl_Struct.Robo_Target_J5;
  RoboControl_Struct.Robo_Target_J6_Last = RoboControl_Struct.Robo_Target_J6;
  RoboControl_Struct.Robo_Target_J7_Last = RoboControl_Struct.Robo_Target_J7;
  RoboControl_Struct.Robo_Target_Clap_Last =
      RoboControl_Struct.Robo_Target_Clap;

  //	RoboControl_Struct.Robo_Target_Camera_Y = (24) * DEG_TO_RAD;
  Referee_Data_Init();
  for (;;) {
    Robo_Task_Dt = DWT_GetDeltaT(&Robo_Task_DWT_Count);
    Gimbal_Control_Struct.J5.dev->data.J5_Control_Angle_Rad =
        GIMBAL_J5_LEGACY_ANGLE(
            Gimbal_Control_Struct.J5.dev->data.Total_Angle_Rad) *
        4.0f;
    motor_update_debug_units(&Gimbal_Control_Struct.J5.dev->data);

    /*===| 如果遥控器连接 |===*/
    if (Remote.If_Remote_Connect) {
      /*===| 选择控制模式：摇杆|键鼠|自定义控制器 |===*/
      if (Remote.Mode != Remote_Mode_S &&
          RoboControl_Struct.Controler != Customer)
        RoboControl_Struct.Controler = Joystick;
      else if (Remote.Mode == Remote_Mode_S &&
               RoboControl_Struct.Controler != Customer)
        RoboControl_Struct.Controler = KeyboardMouse;

      /*===| 判断是否停机 |===*/
      if (Remote.Mode == Remote_Mode_C && RoboControl_Struct.Robo_Enable == 1)
        Robo_Stop();
      else if (
#if GIMBAL_PBD_TEACH_ENABLED && !LEG_CHIRP_TEST
               Remote.Mode == Remote_Mode_N &&
#else
               Remote.Mode != Remote_Mode_C &&
#endif
               RoboControl_Struct.Robo_Enable == 0)
        Robo_Restart();
    } else {
      Robo_Stop();
    }

#if GIMBAL_PBD_TEACH_ENABLED && !LEG_CHIRP_TEST
    /* S 档和正滚轮预备区由 PbD 接管，保持期间停止旧目标与底盘更新。 */
    const uint32_t arm_mode = Gimbal_Pbd_State & JOINT_DIAG_PBD_MODE_MASK;
    if (RoboControl_Struct.Robo_Enable == 0U || Remote.Mode == Remote_Mode_S ||
        Remote.Wheel > GIMBAL_PBD_WHEEL_THRESHOLD || arm_mode >= ARM_MODE_TEACH) {
      s_clap_trigger_last = Remote.Trigger;
      RoboControl_Struct.Robo_Target_Vx = 0.0f;
      RoboControl_Struct.Robo_Target_Vy = 0.0f;
      RoboControl_Struct.Robo_Target_Wz = 0.0f;
      RoboControl_Struct.If_Enable_Leg = 0U;
      RoboControl_Struct.Chassis_State = Chassis_OFF;
      RoboControl_Struct.En_MODE_Flag_2 = 0;
      RoboControl_Struct.En_MODE_Flag_3 = 0;
      ++Remote_Task_DWT_Count;
      osDelay(1);
      continue;
    }
    if (RoboControl_Struct.Chassis_State == Chassis_OFF)
      RoboControl_Struct.Chassis_State = Chassis_STATIC;
#endif

    /*===| 遥控方式 |===*/
    /*===| 遥控器摇杆控制 |===*/
    if (RoboControl_Struct.Controler == Joystick) {
      RemoteControl_Float();
      if (Remote.If_Remote_Data_New == 1 &&
          Remote_Last.If_Remote_Data_New == 1) {
        if (Remote_ReleaseSingle_Pause)
          RoboControl_Struct.Controler = Customer;
        RemoteControl_Bool();
        Remote.If_Remote_Data_New = 0;
        Remote_Last.If_Remote_Data_New = 0;
        RoboControl_Struct.En_MODE_Flag_2 = 0;
        RoboControl_Struct.En_MODE_Flag_3 = 0;
      }
    }
    /*===| 遥控器键鼠控制 |===*/
    else if (RoboControl_Struct.Controler == KeyboardMouse) {
      KeyControl_Float();
      if (Remote.If_Remote_Data_New == 1 &&
          Remote_Last.If_Remote_Data_New == 1) {
        if (Remote_ReleaseSingle_B)
          RoboControl_Struct.Controler = Customer;
        KeyControl_Bool();
        Remote.If_Remote_Data_New = 0;
        Remote_Last.If_Remote_Data_New = 0;
        RoboControl_Struct.En_MODE_Flag_2 = 0;
        RoboControl_Struct.En_MODE_Flag_3 = 0;
      }
    }
    /*===| 自定义控制器控制 |===*/
    else if (RoboControl_Struct.Controler == Customer) {
      if (Remote.Mode == Remote_Mode_N)
        RemoteControl_Float();
      if (Remote.Mode == Remote_Mode_S)
        KeyControl_Float();
      if (Remote.If_Remote_Data_New == 1 &&
          Remote_Last.If_Remote_Data_New == 1) {
        if (Remote_ReleaseSingle_Pause)
          RoboControl_Struct.Controler = Joystick;
        if (Remote_ReleaseSingle_B)
          RoboControl_Struct.Controler = KeyboardMouse;
        Remote.If_Remote_Data_New = 0;
        Remote_Last.If_Remote_Data_New = 0;
      }

      memcpy(&CustomerData, Customer_Controller_Struct.Customer_Controller_Data,
             30);

      RoboControl_Struct.Robo_Target_Yaw =
          0.01f * (float)CustomerData.Angle[0] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[0];
      RoboControl_Struct.Robo_Target_Pitch1 =
          0.01f * (float)CustomerData.Angle[1] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[1];
      RoboControl_Struct.Robo_Target_Pitch2 =
          0.01f * (float)CustomerData.Angle[2] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[2];
      RoboControl_Struct.Robo_Target_J4 =
          0.01f * (float)CustomerData.Angle[3] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[3];
      RoboControl_Struct.Robo_Target_J5 =
          0.01f * (float)CustomerData.Angle[4] *
              ((DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO) / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[4];
      RoboControl_Struct.Robo_Target_J6 =
          0.01f * (float)CustomerData.Angle[5] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[5];
      RoboControl_Struct.Robo_Target_J7 =
          0.01f * (float)CustomerData.Angle[6] * (DEG_TO_RAD / 100.0f) +
          (1 - 0.01f) * RoboControl_Struct.CustomerData_Last_Angle[6];

      /* 自定义控制器滤波历史保留在原始协议坐标；下面完成 Pitch1 两倍映射后，
       * 仅 Pitch1/Pitch2 按各自新零点（-0.8724/-0.4215 rad）做常偏置换算，
       * 避免历史重复偏移或把零点也乘以 2；J4/J6/J7 直接按新零点使用。 */
      RoboControl_Struct.CustomerData_Last_Angle[0] =
          RoboControl_Struct.Robo_Target_Yaw;
      RoboControl_Struct.CustomerData_Last_Angle[1] =
          RoboControl_Struct.Robo_Target_Pitch1;
      RoboControl_Struct.CustomerData_Last_Angle[2] =
          RoboControl_Struct.Robo_Target_Pitch2;
      RoboControl_Struct.CustomerData_Last_Angle[3] =
          RoboControl_Struct.Robo_Target_J4;
      RoboControl_Struct.CustomerData_Last_Angle[4] =
          RoboControl_Struct.Robo_Target_J5;
      RoboControl_Struct.CustomerData_Last_Angle[5] =
          RoboControl_Struct.Robo_Target_J6;
      RoboControl_Struct.CustomerData_Last_Angle[6] =
          RoboControl_Struct.Robo_Target_J7;

      if (CustomerData.Encoder_Button == 0) //旋转编码器控制底盘左右
      {
        RoboControl_Struct.En_MODE_Flag = 0;
        RoboControl_Struct.En_MODE_Flag_3 = 0;

        //				if(CustomerData_Last.Rotary_Position -
        // CustomerData.Rotary_Position>=4 && RoboControl_Struct.En_MODE_Flag_2
        //==0)
        //				{
        //					CustomerData_Last.Rotary_Position
        //= CustomerData.Rotary_Position;
        // RoboControl_Struct.En_MODE_Flag_2 = 1;
        //				}
        //				else
        // if(CustomerData_Last.Rotary_Position
        //- CustomerData.Rotary_Position<=-4 &&
        // RoboControl_Struct.En_MODE_Flag_2
        //==0)
        //				{
        //					CustomerData_Last.Rotary_Position
        //= CustomerData.Rotary_Position;
        // RoboControl_Struct.En_MODE_Flag_2 = -1;
        //				}
        //				else
        // if(CustomerData_Last.Rotary_Position
        //- CustomerData.Rotary_Position<=-4 &&
        // RoboControl_Struct.En_MODE_Flag_2
        //==1)
        //				{
        //					CustomerData_Last.Rotary_Position
        //= CustomerData.Rotary_Position;
        // RoboControl_Struct.En_MODE_Flag_2 = 0;
        //				}
        //				else
        // if(CustomerData_Last.Rotary_Position
        //- CustomerData.Rotary_Position>=4 && RoboControl_Struct.En_MODE_Flag_2
        //==-1)
        //				{
        //					CustomerData_Last.Rotary_Position
        //= CustomerData.Rotary_Position;
        // RoboControl_Struct.En_MODE_Flag_2 = 0;
        //				}
        //				RoboControl_Struct.Robo_Target_Camera_Y
        //+= CustomerData.Rotary_Position;
      } else if (CustomerData.Encoder_Button == 1) {
        RoboControl_Struct.En_MODE_Flag = 1;
        //				RoboControl_Struct.En_MODE_Flag_2 = 0;

        if (CustomerData_Last.Rotary_Position - CustomerData.Rotary_Position >=
                5 &&
            RoboControl_Struct.En_MODE_Flag_3 == 0) {
          CustomerData_Last.Rotary_Position = CustomerData.Rotary_Position;
          RoboControl_Struct.En_MODE_Flag_3 = 1;
        } else if (CustomerData_Last.Rotary_Position -
                           CustomerData.Rotary_Position <=
                       -5 &&
                   RoboControl_Struct.En_MODE_Flag_3 == 0) {
          CustomerData_Last.Rotary_Position = CustomerData.Rotary_Position;
          RoboControl_Struct.En_MODE_Flag_3 = -1;
        } else if (CustomerData_Last.Rotary_Position -
                           CustomerData.Rotary_Position <=
                       -5 &&
                   RoboControl_Struct.En_MODE_Flag_3 == 1) {
          CustomerData_Last.Rotary_Position = CustomerData.Rotary_Position;
          RoboControl_Struct.En_MODE_Flag_3 = 0;
        } else if (CustomerData_Last.Rotary_Position -
                           CustomerData.Rotary_Position >=
                       5 &&
                   RoboControl_Struct.En_MODE_Flag_3 == -1) {
          CustomerData_Last.Rotary_Position = CustomerData.Rotary_Position;
          RoboControl_Struct.En_MODE_Flag_3 = 0;
        }
        //				RoboControl_Struct.Robo_Target_Camera_X
        //+= CustomerData.Rotary_Position;
      }

      if (CustomerData.Joy_Button == 1) {
        if (RoboControl_Struct.Joy_MODE_Flag == 1) {
          RoboControl_Struct.Robo_Target_Camera_X = (0) * DEG_TO_RAD;
          //					RoboControl_Struct.Robo_Target_Camera_Y
          //= 24;
          RoboControl_Struct.Joy_MODE_Flag = 0;
        } else if (RoboControl_Struct.Joy_MODE_Flag == 0) {
          RoboControl_Struct.Robo_Target_Camera_X -=
              (Robo_Task_Dt * 100.0f * CustomerData.Joy_X) * DEG_TO_RAD;
          //					RoboControl_Struct.Robo_Target_Camera_Y
          //+= Robo_Task_Dt * 100.0f * CustomerData.Joy_Y;
        }
      } else if (CustomerData.Joy_Button == 0) {
        RoboControl_Struct.Joy_MODE_Flag = 1;
      }
      RoboControl_Struct.Robo_Target_Pitch1 =
          2.0f * RoboControl_Struct.Robo_Target_Pitch1 + 0.8724f;
      RoboControl_Struct.Robo_Target_Pitch2 += 0.4215f;
      if (CustomerData.K1 == 0)
        Robo_Clap_Set_Open(1U);
      if (CustomerData.K2 == 0)
        Robo_Clap_Set_Open(0U);
    }

    /*===| 控制参数限幅（与 Gimbal.c 的 joint_init_limits 共用 Gimbal.h
     * 限位宏；Control_Filter 内部会对输入/输出/Last 二次限幅）|===*/
    Robo_Limit_Arm_Targets();
    Limit_float(&RoboControl_Struct.Robo_Target_Camera_Y, (100) * DEG_TO_RAD,
                (3) * DEG_TO_RAD);
    Limit_float(&RoboControl_Struct.Robo_Target_Camera_X, (180) * DEG_TO_RAD,
                (-180) * DEG_TO_RAD);

    Limit_float(&RoboControl_Struct.Robo_Target_Leg_Angle, (-1) * DEG_TO_RAD,
                (-41) * DEG_TO_RAD);
    /*===| 根据底盘运动状态得到Wz |===*/
    Get_Chassis_Wz();

    /*===| 控制参数低通滤波（滤波后严格处于软限位内）|===*/
    Control_Filter();
    Robo_Limit_Arm_Targets();

    Remote_Task_DWT_Count++;

    osDelay(1);
  }
}

/**
 * @brief 根据底盘运动状态得到Wz
 */
void Get_Chassis_Wz(void) {
  /*===| 底盘关闭 |===*/
  //    if(RoboControl_Struct.Chassis_State == Chassis_OFF)
  //    {
  //        RoboControl_Struct.Robo_Target_Wz = 0;
  //    }
  //    /*===| 底盘静止 |===*/
  //    else if(RoboControl_Struct.Chassis_State == Chassis_STATIC)
  //    {
  //        RoboControl_Struct.Robo_Target_Wz = 0;
  //    }
  //    /*===| 底盘跟随模式 |===*/
  //    else if(RoboControl_Struct.Chassis_State == Chassis_FOLLOW)
  //    {
  //        PID_Position_Calculate(&RoboGimbal_Wz_PID_Struct, 0,
  //        RoboControl_Struct.Yaw_Err); RoboControl_Struct.Robo_Target_Wz =
  //        RoboGimbal_Wz_PID_Struct.Output;
  //    }
  //    /*===| 底盘侧向跟随模式 |===*/
  //    else if(RoboControl_Struct.Chassis_State == Chassis_F_SIDE)
  //    {
  //        PID_Position_Calculate(&RoboGimbal_Wz_PID_Struct, 2.0f *
  //        (RoboControl_Struct.Chassis_Follow_45_Direction_Flag - 0.5f) * 45,
  //        RoboControl_Struct.Yaw_Err); RoboControl_Struct.Robo_Target_Wz =
  //        RoboGimbal_Wz_PID_Struct.Output;
  //    }
  //    /*===| 底盘小陀螺 |===*/
  //    else if(RoboControl_Struct.Chassis_State == Chassis_SPIN)
  //    {
  //        /*===| 小陀螺得到Wz,每次切换正反转 |===*/
  //        if(RoboControl_Struct.SPIN_Direction_Flag)
  //        {
  //            RoboControl_Struct.Robo_Target_Wz = Robo_Wz_MaxSpeed;
  //        }
  //        else
  //        {
  //            RoboControl_Struct.Robo_Target_Wz = -Robo_Wz_MaxSpeed;
  //        }
  //        /*===| 根据档位限制旋转速度，遥控器控制状态不限制 |===*/
  //        RoboControl_Struct.Robo_Target_Wz =
  //        RoboControl_Struct.Robo_Target_Wz * (1.0f +
  //        RoboControl_Struct.Chassis_Speed_Level) / 6.0f;
  //
  //        Gimbal_Control_Struct.Yaw.dev->data.Round = 0;
  //    }
  //    /*===| 冲刺模式 |===*/
  //    else if(RoboControl_Struct.Chassis_State == Chassis_DASH)
  //    {
  //        /*===| 如果底盘没有回正，则等待底盘回到正方向 |===*/
  //        if(RoboControl_Struct.Yaw_Err > 5.0f || RoboControl_Struct.Yaw_Err <
  //        -5.0f)
  //        {
  //            RoboControl_Struct.Chassis_State = Chassis_FOLLOW;
  //            PID_Position_Calculate(&RoboGimbal_Wz_PID_Struct, 0,
  //            RoboControl_Struct.Yaw_Err); RoboControl_Struct.Robo_Target_Wz =
  //            RoboGimbal_Wz_PID_Struct.Output;
  //        }
  //        else
  //        {
  //            RoboControl_Struct.Chassis_State = Chassis_DASH;
  //            RoboControl_Struct.Robo_Target_Wz = 0;
  //        }
  //    }
}

#if defined(GIMBAL_ANY_MIT_ENABLED) && GIMBAL_ANY_MIT_ENABLED
/* 手动摇杆点动松手瞬间把目标锁存到“当前轨迹参考位置 + 刹车距离
 * v*|v|/(2*a_max)”（按电机当前速度反馈计算完全停下的位置），
 * 避免快打杆积累超前滞后，同时防止仅锁存 q_ref 造成减速过冲后回弹。 */
static void Robo_Latch_MIT_Jog_Release(uint8_t jog_now, uint8_t *jog_last,
                                       uint8_t preset_active,
                                       const joint_mit_t *jm, float *target,
                                       float *target_last) {
  if (jog_last == NULL)
    return;
  if (jog_now != 0U) {
    *jog_last = 1U;
    return;
  }
  if (*jog_last != 0U) {
    *jog_last = 0U;
    if (preset_active != 0U || jm == NULL || target == NULL)
      return;

    /* Gimbal_Task(Normal3) 优先级高于 Remote_Rx_Task(Normal1)，
       关中断一次性锁存轨迹与反馈快照，避免跨任务读取撕裂。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t traj_synced = jm->trajectory_synced;
    uint8_t traj_enabled = jm->trajectory_enabled;
    float q_ref = jm->trajectory_position_ref;
    float a_max = jm->trajectory.raw.limits.a_max;
    uint8_t fb_init = jm->feedback.initialized;
    float v_fb = jm->feedback.velocity;
    uint8_t limit_en = jm->limit_enabled;
    float q_min = jm->q_min;
    float q_max = jm->q_max;
    if (primask == 0U)
      __enable_irq();

    if (traj_synced == 0U || !isfinite(q_ref))
      return;

    float q_stop = q_ref;
    if (traj_enabled != 0U && fb_init != 0U && isfinite(v_fb) &&
        isfinite(a_max) && a_max > 0.0f) {
      /* 保留速度符号的刹车距离 s = v * |v| / (2 * a_max) */
      float stop_dist = v_fb * (0.5f * fabsf(v_fb) / a_max);
      if (isfinite(stop_dist) && isfinite(q_ref + stop_dist))
        q_stop = q_ref + stop_dist;
    }

    if (limit_en != 0U && isfinite(q_min) && isfinite(q_max) && q_min < q_max) {
      Limit_float(&q_stop, q_max, q_min);
    }

    *target = q_stop;
    if (target_last != NULL)
      *target_last = q_stop;
  }
}
#endif

/**
 * @brief 将输入浮点目标消毒（防 NaN/Inf）并限幅在 [min_val, max_val]
 */
static void Robo_Clamp_Finite(float *val, float max_val, float min_val,
                              float fallback) {
  if (val == NULL || max_val < min_val)
    return;
  if (!isfinite(*val))
    *val = fallback;
  Limit_float(val, max_val, min_val);
}

/**
 * @brief 统一机械臂 8 轴目标限幅（与 Gimbal.h 限位宏保持一致）
 */
static void Robo_Limit_Arm_Targets(void) {
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_Yaw, GIMBAL_YAW_MAX_RAD,
                    GIMBAL_YAW_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_Pitch1,
                    GIMBAL_PITCH1_MAX_RAD, GIMBAL_PITCH1_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_Pitch2,
                    GIMBAL_PITCH2_MAX_RAD, GIMBAL_PITCH2_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_J4, GIMBAL_J4_MAX_RAD,
                    GIMBAL_J4_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_J5, GIMBAL_J5_MAX_RAD,
                    GIMBAL_J5_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_J6, GIMBAL_J6_MAX_RAD,
                    GIMBAL_J6_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_J7, GIMBAL_J7_MAX_RAD,
                    GIMBAL_J7_MIN_RAD, 0.0f);
  Robo_Clamp_Finite(&RoboControl_Struct.Robo_Target_Clap, GIMBAL_CLAP_MAX_RAD,
                    GIMBAL_CLAP_MIN_RAD, GIMBAL_CLAP_OPEN_RAD);
}

/**
 * @brief 单轴目标一阶低通滤波，并在滤波前后同步夹紧目标与历史值
 */
static float Robo_Filter_Axis(float target, float *last, float min_val,
                              float max_val, float fallback) {
  float t = isfinite(target) ? target : fallback;
  Limit_float(&t, max_val, min_val);
  float l = (last != NULL && isfinite(*last)) ? *last : t;
  Limit_float(&l, max_val, min_val);
  float out = 0.3f * t + (1.0f - 0.3f) * l;
  Limit_float(&out, max_val, min_val);
  if (last != NULL)
    *last = out;
  return out;
}

#if defined(GIMBAL_ANY_MIT_ENABLED) && GIMBAL_ANY_MIT_ENABLED
/* 已迁移 MIT 的轴旁路 1 kHz 一阶滞后滤波，仅做有限值/软限位夹紧并同步历史值 */
static float Robo_Bypass_Filter_Axis(float target, float *last, float min_val,
                                     float max_val, float fallback) {
  float t = target;
  Robo_Clamp_Finite(&t, max_val, min_val, fallback);
  if (last != NULL)
    *last = t;
  return t;
}
#endif

/**
 * @brief 输入参数低通滤波
 */
void Control_Filter(void) {
#if defined(GIMBAL_USE_MIT_YAW) && GIMBAL_USE_MIT_YAW
  RoboControl_Struct.Robo_Target_Yaw =
      Robo_Bypass_Filter_Axis(RoboControl_Struct.Robo_Target_Yaw,
                              &RoboControl_Struct.Robo_Target_Yaw_Last,
                              GIMBAL_YAW_MIN_RAD, GIMBAL_YAW_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_Yaw =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_Yaw,
                       &RoboControl_Struct.Robo_Target_Yaw_Last,
                       GIMBAL_YAW_MIN_RAD, GIMBAL_YAW_MAX_RAD, 0.0f);
#endif
#if defined(GIMBAL_USE_MIT_PITCH1) && GIMBAL_USE_MIT_PITCH1
  RoboControl_Struct.Robo_Target_Pitch1 = Robo_Bypass_Filter_Axis(
      RoboControl_Struct.Robo_Target_Pitch1,
      &RoboControl_Struct.Robo_Target_Pitch1_Last, GIMBAL_PITCH1_MIN_RAD,
      GIMBAL_PITCH1_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_Pitch1 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_Pitch1,
                       &RoboControl_Struct.Robo_Target_Pitch1_Last,
                       GIMBAL_PITCH1_MIN_RAD, GIMBAL_PITCH1_MAX_RAD, 0.0f);
#endif
#if defined(GIMBAL_USE_MIT_PITCH2) && GIMBAL_USE_MIT_PITCH2
  RoboControl_Struct.Robo_Target_Pitch2 = Robo_Bypass_Filter_Axis(
      RoboControl_Struct.Robo_Target_Pitch2,
      &RoboControl_Struct.Robo_Target_Pitch2_Last, GIMBAL_PITCH2_MIN_RAD,
      GIMBAL_PITCH2_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_Pitch2 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_Pitch2,
                       &RoboControl_Struct.Robo_Target_Pitch2_Last,
                       GIMBAL_PITCH2_MIN_RAD, GIMBAL_PITCH2_MAX_RAD, 0.0f);
#endif
#if defined(GIMBAL_USE_MIT_J4) && GIMBAL_USE_MIT_J4
  RoboControl_Struct.Robo_Target_J4 =
      Robo_Bypass_Filter_Axis(RoboControl_Struct.Robo_Target_J4,
                              &RoboControl_Struct.Robo_Target_J4_Last,
                              GIMBAL_J4_MIN_RAD, GIMBAL_J4_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_J4 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_J4,
                       &RoboControl_Struct.Robo_Target_J4_Last,
                       GIMBAL_J4_MIN_RAD, GIMBAL_J4_MAX_RAD, 0.0f);
#endif
#if defined(GIMBAL_USE_MIT_J5) && GIMBAL_USE_MIT_J5
  RoboControl_Struct.Robo_Target_J5 =
      Robo_Bypass_Filter_Axis(RoboControl_Struct.Robo_Target_J5,
                              &RoboControl_Struct.Robo_Target_J5_Last,
                              GIMBAL_J5_MIN_RAD, GIMBAL_J5_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_J5 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_J5,
                       &RoboControl_Struct.Robo_Target_J5_Last,
                       GIMBAL_J5_MIN_RAD, GIMBAL_J5_MAX_RAD, 0.0f);
#endif
#if defined(GIMBAL_USE_MIT_J6) && GIMBAL_USE_MIT_J6
  RoboControl_Struct.Robo_Target_J6 =
      Robo_Bypass_Filter_Axis(RoboControl_Struct.Robo_Target_J6,
                              &RoboControl_Struct.Robo_Target_J6_Last,
                              GIMBAL_J6_MIN_RAD, GIMBAL_J6_MAX_RAD, 0.0f);
#else
  RoboControl_Struct.Robo_Target_J6 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_J6,
                       &RoboControl_Struct.Robo_Target_J6_Last,
                       GIMBAL_J6_MIN_RAD, GIMBAL_J6_MAX_RAD, 0.0f);
#endif
  RoboControl_Struct.Robo_Target_J7 =
      Robo_Filter_Axis(RoboControl_Struct.Robo_Target_J7,
                       &RoboControl_Struct.Robo_Target_J7_Last,
                       GIMBAL_J7_MIN_RAD, GIMBAL_J7_MAX_RAD, 0.0f);
}

/**
 * @brief 遥控器控制
 */
void RemoteControl_Float(void) {
  if (Remote_Release_Pause) {
    /* Pitch1/Pitch2 预设姿态与阈值均已换算到新软件零点坐标 [rad]
     * （Pitch1 零偏 -0.8724 rad，Pitch2 零偏 -0.4215 rad）；J7
     * 直接按新零点使用。 */
    if (Remote_Press_Custom_L && Remote.Wheel > -0.6f && Remote.Wheel < 0.6f) {
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (0) * DEG_TO_RAD,
                            &RoboControl_Struct.Robo_Target_Yaw,
                            (Yaw_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, 0.523334f,
                            &RoboControl_Struct.Robo_Target_Pitch1,
                            (Pitch1_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.246967f,
                            &RoboControl_Struct.Robo_Target_Pitch2,
                            (Pitch2_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (0) * DEG_TO_RAD,
                            &RoboControl_Struct.Robo_Target_J4,
                            (J4_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                            (0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                            &RoboControl_Struct.Robo_Target_J5,
                            (J5_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (0) * DEG_TO_RAD,
                            &RoboControl_Struct.Robo_Target_J6,
                            (J6_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Acc_Slow((0.0f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
               (J7_speed)*DEG_TO_RAD, Robo_Task_Dt);
      Acc_Slow((1) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_Leg_Angle,
               (35.0f) * DEG_TO_RAD, Robo_Task_Dt);
      RoboControl_Struct.Robo_Target_Camera_X = (0) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_Camera_Y = (24) * DEG_TO_RAD;
    }
    if (Remote.Wheel > -0.6f && Remote.Wheel < 0.6f) {
      RoboControl_Struct.If_Enable_Leg = 1;
      RoboControl_Struct.Robo_Target_Vx =
          Robo_Vx_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f *
          Remote.Left_X; //+ 0.3*RoboControl_Struct.En_MODE_Flag_2;
      RoboControl_Struct.Robo_Target_Vy =
          Robo_Vy_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f *
          Remote.Left_Y;
      RoboControl_Struct.Robo_Target_Wz =
          Robo_Wz_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f *
              Remote.Right_X +
          0.5 * RoboControl_Struct.En_MODE_Flag_3;
      //			RoboControl_Struct.Robo_Target_Yaw -=
      //(Robo_Task_Dt * 200.0f * Remote.Right_X) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_Leg_Angle +=
          (Robo_Task_Dt * 35 * Remote.Right_Y) * DEG_TO_RAD;
      //			RoboControl_Struct.Robo_Target_Camera_X -=
      //(Robo_Task_Dt * 100.0f * Remote.Right_X) * DEG_TO_RAD; 自动上台阶
      if (RoboControl_Struct.auto_up_flag == 1) {
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, -0.416258f,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              (Pitch2_speed)*DEG_TO_RAD, Robo_Task_Dt);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (-4) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              (Yaw_speed)*DEG_TO_RAD, Robo_Task_Dt);
        Limit_float(&RoboControl_Struct.Robo_Target_Vy, 0.9, -1.0);
        if (fabsf(INS.atanyz * DEG_TO_RAD) < 157 * DEG_TO_RAD &&
            Remote.Left_Y > 0.2f) {
          //							Buzzer_Set_SoundEffect
          //(Buzzer_SoundEffect_Aim_ON);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -2.356459f,
                                &RoboControl_Struct.Robo_Target_Pitch1,
                                (Pitch1_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, -1.062030f,
                                &RoboControl_Struct.Robo_Target_Pitch2,
                                (Pitch2_speed)*DEG_TO_RAD, Robo_Task_Dt);
          RoboControl_Struct.auto_up_flag_2 = 1;
        }
        if (RoboControl_Struct.Robo_Target_Pitch1 < -2.181926f &&
            Remote.Left_Y > 0.2f && RoboControl_Struct.auto_up_flag_2 == 1) {
          Acc_Slow((-41) * DEG_TO_RAD,
                   &RoboControl_Struct.Robo_Target_Leg_Angle,
                   (45.0f) * DEG_TO_RAD, Robo_Task_Dt);
          if (RoboControl_Struct.Robo_Target_Leg_Angle < (-40.5) * DEG_TO_RAD) {
            RoboControl_Struct.auto_up_flag_2 = 0;
          }
        }

        if (fabsf(INS.atanyz * DEG_TO_RAD) > 173 * DEG_TO_RAD &&
            Remote.Left_Y > 0.2f) {
          //							Buzzer_Set_SoundEffect
          //(Buzzer_SoundEffect_Aim_OFF);
          RoboControl_Struct.auto_up_flag_2 = 0;
          Acc_Slow((-1) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_Leg_Angle,
                   (100.0f) * DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, 0.523334f,
                                &RoboControl_Struct.Robo_Target_Pitch1,
                                (Pitch1_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.246967f,
                                &RoboControl_Struct.Robo_Target_Pitch2,
                                (Pitch2_speed)*DEG_TO_RAD, Robo_Task_Dt);
        }
      }
    } else {
      RoboControl_Struct.Robo_Target_Vx = 0;
      RoboControl_Struct.Robo_Target_Vy = 0;
      RoboControl_Struct.Robo_Target_Wz = 0;
    }
    /* Trigger 上升沿在 1 kHz 任务内做单次边沿检测；不使用每 100 ms 才刷新一次的
     * Remote_Last.Trigger，也不每拍强行覆盖
     * Robo_Target_Clap，避免按住时连续翻转或冲掉同步/K1K2 目标。 */
    {
      uint8_t trigger_now =
          (Remote.If_Remote_Connect != 0U && Remote.Trigger != 0U) ? 1U : 0U;
      if (trigger_now != 0U && s_clap_trigger_last == 0U) {
        Robo_Clap_Set_Open((uint8_t)(RoboControl_Struct.clap_flag ^ 1U));
      }
      s_clap_trigger_last = trigger_now;
    }

    if (Remote.Wheel < -0.6f) {
      RoboControl_Struct.Robo_Target_Pitch1 -=
          (Robo_Task_Dt * 55.0f * (Remote.Left_Y)) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_Pitch2 -=
          (Robo_Task_Dt * 55.0f * Remote.Right_Y) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_J4 +=
          (Robo_Task_Dt * 55.0f * Remote.Left_X) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_J5 +=
          (Robo_Task_Dt * 55.0f * Remote.Right_X) *
          (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO);
#if !GIMBAL_PBD_TEACH_ENABLED || LEG_CHIRP_TEST
    /* 仅在旧测试配置中保留正滚轮的手动和自动动作。 */
    } else if (Remote.Wheel > 0.6f) {
      RoboControl_Struct.Robo_Target_J6 -=
          (Robo_Task_Dt * 55.0f * Remote.Right_Y) * DEG_TO_RAD;
      RoboControl_Struct.Robo_Target_J7 -=
          (Robo_Task_Dt * 55.0f * Remote.Right_X) * DEG_TO_RAD;
      //自动存矿
      if (Remote.Left_X > 0.6f &&
          Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad >=
              -1.728141f) {
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (-168.2) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              (Yaw_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.749085f,
                              &RoboControl_Struct.Robo_Target_Pitch1,
                              (Pitch1_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, -0.049739f,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              (Pitch2_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (36.7) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J4,
                              (J4_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-54.3) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (55.0f) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-14.8) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J6,
                              (J6_speed)*DEG_TO_RAD, 0.001f);
        Acc_Slow((-1.9f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
                 (J7_speed)*DEG_TO_RAD, 0.001f);
      } else if (Remote.Left_X > 0.6f &&
                 Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad <
                     -1.728141f) {
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-33.8) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
      }

      if (Remote.Left_X < -0.6f &&
          Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad >=
              -1.693234f) {
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (140.5) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              (Yaw_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.717669f,
                              &RoboControl_Struct.Robo_Target_Pitch1,
                              (Pitch1_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.018329f,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              (Pitch2_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (-3.0) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J4,
                              (J4_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-55.9) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-3.1) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J6,
                              (J6_speed)*DEG_TO_RAD, 0.001f);
        Acc_Slow((15.2f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
                 (J7_speed)*DEG_TO_RAD, 0.001f);
      } else if (Remote.Left_X < -0.6f &&
                 Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad <
                     -1.693234f) {
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-19.1) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
      }

      //自动取矿

      if (Remote.Left_Y > 0.6f && Robo_Clap_Angle_Rad() > GIMBAL_CLAP_MID_RAD) {
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (-180.4) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              (Yaw_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.967251f,
                              &RoboControl_Struct.Robo_Target_Pitch1,
                              (Pitch1_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.208570f,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              (Pitch2_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (39.5) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J4,
                              (J4_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-60) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-10.3) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J6,
                              (J6_speed)*DEG_TO_RAD, 0.001f);
        Acc_Slow((-1.9f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
                 (J7_speed)*DEG_TO_RAD, 0.001f);

      } else if (Remote.Left_Y > 0.6f &&
                 Robo_Clap_Angle_Rad() <= GIMBAL_CLAP_MID_RAD) {
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-90) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
      }

      if (Remote.Left_Y < -0.6f &&
          Robo_Clap_Angle_Rad() > GIMBAL_CLAP_MID_RAD) {
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (137.1) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              (Yaw_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.860786f,
                              &RoboControl_Struct.Robo_Target_Pitch1,
                              (Pitch1_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.150974f,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              (Pitch2_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (11.8) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J4,
                              (J4_speed)*DEG_TO_RAD, 0.001f);
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-40.0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
        Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-3.1) * DEG_TO_RAD,
                              &RoboControl_Struct.Robo_Target_J6,
                              (J6_speed)*DEG_TO_RAD, 0.001f);
        Acc_Slow((27.0f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
                 (J7_speed)*DEG_TO_RAD, 0.001f);
      } else if (Remote.Left_Y < -0.6f &&
                 Robo_Clap_Angle_Rad() <= GIMBAL_CLAP_MID_RAD) {
        Robo_Move_Target_Axis(
            GIMBAL_USE_MIT_J5, (-85) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
            &RoboControl_Struct.Robo_Target_J5,
            (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO), 0.001f);
      }

      if (Remote_Press_Custom_L) {
        if (Robo_Clap_Angle_Rad() <= GIMBAL_CLAP_MID_RAD) {
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (0) * DEG_TO_RAD,
                                &RoboControl_Struct.Robo_Target_Yaw,
                                (Yaw_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, 0.523334f,
                                &RoboControl_Struct.Robo_Target_Pitch1,
                                (Pitch1_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.246967f,
                                &RoboControl_Struct.Robo_Target_Pitch2,
                                (Pitch2_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (88.5) * DEG_TO_RAD,
                                &RoboControl_Struct.Robo_Target_J4,
                                (J4_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Robo_Move_Target_Axis(
              GIMBAL_USE_MIT_J5, (0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
              &RoboControl_Struct.Robo_Target_J5,
              (J5_speed) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
              Robo_Task_Dt);
          Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (78.7) * DEG_TO_RAD,
                                &RoboControl_Struct.Robo_Target_J6,
                                (J6_speed)*DEG_TO_RAD, Robo_Task_Dt);
          Acc_Slow((81.0f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
                   (J7_speed)*DEG_TO_RAD, Robo_Task_Dt);
        }
      }
#endif
    }
  }
#if defined(GIMBAL_ANY_MIT_ENABLED) && GIMBAL_ANY_MIT_ENABLED
  {
    const uint8_t wheel_neg =
        (Remote_Release_Pause && Remote.Wheel < -0.6f) ? 1U : 0U;
#if GIMBAL_PBD_TEACH_ENABLED && !LEG_CHIRP_TEST
    const uint8_t wheel_pos = 0U;
#else
    const uint8_t wheel_pos =
        (Remote_Release_Pause && Remote.Wheel > 0.6f) ? 1U : 0U;
#endif
    const uint8_t wheel_mid =
        (Remote_Release_Pause && Remote.Wheel > -0.6f && Remote.Wheel < 0.6f)
            ? 1U
            : 0U;
    const uint8_t preset_neg_axes =
        (Remote_Release_Pause &&
         ((Remote_Press_Custom_L && wheel_mid != 0U) ||
          (Remote_Press_Custom_L && wheel_pos != 0U) ||
          (wheel_mid != 0U && RoboControl_Struct.auto_up_flag != 0U) ||
          (wheel_pos != 0U &&
           (fabsf(Remote.Left_X) > 0.6f || fabsf(Remote.Left_Y) > 0.6f))))
            ? 1U
            : 0U;
#if defined(GIMBAL_USE_MIT_PITCH1) && GIMBAL_USE_MIT_PITCH1
    static uint8_t s_jog_last_p1 = 0U;
    Robo_Latch_MIT_Jog_Release(
        (wheel_neg != 0U && fabsf(Remote.Left_Y) > 1e-4f) ? 1U : 0U,
        &s_jog_last_p1, preset_neg_axes, &Gimbal_Control_Struct.Pitch1_MIT,
        &RoboControl_Struct.Robo_Target_Pitch1,
        &RoboControl_Struct.Robo_Target_Pitch1_Last);
#endif
#if defined(GIMBAL_USE_MIT_PITCH2) && GIMBAL_USE_MIT_PITCH2
    static uint8_t s_jog_last_p2 = 0U;
    Robo_Latch_MIT_Jog_Release(
        (wheel_neg != 0U && fabsf(Remote.Right_Y) > 1e-4f) ? 1U : 0U,
        &s_jog_last_p2, preset_neg_axes, &Gimbal_Control_Struct.Pitch2_MIT,
        &RoboControl_Struct.Robo_Target_Pitch2,
        &RoboControl_Struct.Robo_Target_Pitch2_Last);
#endif
#if defined(GIMBAL_USE_MIT_J4) && GIMBAL_USE_MIT_J4
    static uint8_t s_jog_last_j4 = 0U;
    Robo_Latch_MIT_Jog_Release(
        (wheel_neg != 0U && fabsf(Remote.Left_X) > 1e-4f) ? 1U : 0U,
        &s_jog_last_j4, preset_neg_axes, &Gimbal_Control_Struct.J4_MIT,
        &RoboControl_Struct.Robo_Target_J4,
        &RoboControl_Struct.Robo_Target_J4_Last);
#endif
#if defined(GIMBAL_USE_MIT_J5) && GIMBAL_USE_MIT_J5
    static uint8_t s_jog_last_j5 = 0U;
    Robo_Latch_MIT_Jog_Release(
        (wheel_neg != 0U && fabsf(Remote.Right_X) > 1e-4f) ? 1U : 0U,
        &s_jog_last_j5, preset_neg_axes, &Gimbal_Control_Struct.J5_MIT,
        &RoboControl_Struct.Robo_Target_J5,
        &RoboControl_Struct.Robo_Target_J5_Last);
#endif
#if defined(GIMBAL_USE_MIT_J6) && GIMBAL_USE_MIT_J6
    static uint8_t s_jog_last_j6 = 0U;
    Robo_Latch_MIT_Jog_Release(
        (wheel_pos != 0U && fabsf(Remote.Right_Y) > 1e-4f) ? 1U : 0U,
        &s_jog_last_j6, preset_neg_axes, &Gimbal_Control_Struct.J6_MIT,
        &RoboControl_Struct.Robo_Target_J6,
        &RoboControl_Struct.Robo_Target_J6_Last);
#endif
  }
#endif
}

void RemoteControl_Bool(void) {
  /*===| 单击左键重置关节 |===*/
  //    if(Remote_Press_Custom_L)
  //    {
  //				Acc_Slow(0,
  //&RoboControl_Struct.Robo_Target_Yaw,9220.0f,Robo_Task_Dt);
  // Acc_Slow(0.697867f,
  // &RoboControl_Struct.Robo_Target_Pitch1, (9220.0f) * DEG_TO_RAD,
  // Robo_Task_Dt); Acc_Slow(0.421500f,
  // &RoboControl_Struct.Robo_Target_Pitch2, (9220.0f) * DEG_TO_RAD,
  // Robo_Task_Dt); Acc_Slow((0) * DEG_TO_RAD,
  // &RoboControl_Struct.Robo_Target_J4, (9220.0f) * DEG_TO_RAD, Robo_Task_Dt);
  // Acc_Slow((0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
  // &RoboControl_Struct.Robo_Target_J5, (9220.0f) * (DEG_TO_RAD /
  // GIMBAL_J5_CONTROL_RATIO), Robo_Task_Dt); Acc_Slow((0) * DEG_TO_RAD,
  // &RoboControl_Struct.Robo_Target_J6, (9220.0f) * DEG_TO_RAD, Robo_Task_Dt);
  // Acc_Slow((0.0f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
  // (9220.0f) * DEG_TO_RAD, Robo_Task_Dt);

  //        RoboControl_Struct.Robo_Target_Yaw = (0) * DEG_TO_RAD;
  //        RoboControl_Struct.Robo_Target_Pitch1 = 0.697867f;
  //        RoboControl_Struct.Robo_Target_Pitch2 = 0.421500f;
  //        RoboControl_Struct.Robo_Target_J4 = (0) * DEG_TO_RAD;
  //        RoboControl_Struct.Robo_Target_J5 =
  //            (0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO);
  //        RoboControl_Struct.Robo_Target_J6 = (0) * DEG_TO_RAD;
  //        RoboControl_Struct.Robo_Target_J7 = (0.0f) * DEG_TO_RAD;
  //    }

  /* Clap 开合切换已由 RemoteControl_Float() 按 1 kHz Trigger 上升沿与 clap_flag
     统一处理； 此处不再基于 100 ms 刷新的 Remote_Last 二次改写
     Robo_Target_Clap，避免延迟回弹。 */

  /*===| 按住Pause并控制摇杆进入组合功能 |===*/
  if (Remote_Press_Pause) {
    /*===| 自定义功能-Pause+右按键 设置零点|===*/
    if (Remote_PressSingle_Custom_R) {
      RoboControl_Struct.IF_Seting_Zero = 1;
    }

    /*===| 自定义功能-左摇杆向右 |===*/
    if (Remote.Left_X > 0.8f && Remote_Last.Left_X < 0.8f) {
      /*===| 底盘跟随模式 |===*/
      RoboControl_Struct.Chassis_State = Chassis_STATIC;
    }
    /*===| 自定义功能-左摇杆向左 |===*/
    else if (Remote.Left_X < -0.8f && Remote_Last.Left_X > -0.8f) {
      /*===| 底盘静止模式 |===*/
      RoboControl_Struct.Chassis_State = Chassis_STATIC;
    }
    /*===| 自定义功能-左摇杆向上 |===*/
    if (Remote.Left_Y > 0.8f && Remote_Last.Left_Y < 0.8f) {
      RoboControl_Struct.Refresh_UI_Flag = 1;
    }
    /*===| 自定义功能-左摇杆向下 |===*/
    else if (Remote.Left_Y < -0.8f && Remote_Last.Left_Y > -0.8f) {
      RoboControl_Struct.Refresh_UI_Flag = 0;
    }
    /*===| 自定义功能-右摇杆向右 |===*/
    if (Remote.Right_X > 0.8f && Remote_Last.Right_X < 0.8f) {
      /*===| 速度等级+1 |===*/
      RoboControl_Struct.Chassis_Speed_Level += 1;
      if (RoboControl_Struct.Chassis_Speed_Level > 5)
        RoboControl_Struct.Chassis_Speed_Level = 5;
    }
    /*===| 自定义功能-右摇杆向左 |===*/
    else if (Remote.Right_X < -0.8f && Remote_Last.Right_X > -0.8f) {
      /*===| 速度等级-1 |===*/
      RoboControl_Struct.Chassis_Speed_Level -= 1;
      if (RoboControl_Struct.Chassis_Speed_Level < 1)
        RoboControl_Struct.Chassis_Speed_Level = 1;
    }
    /*===| 自定义功能-右摇杆向上 |===*/
    if (Remote.Right_Y > 0.8f && Remote_Last.Right_Y < 0.8f) {
      RoboControl_Struct.If_Enable_Leg = 1;
      //            Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_ON);
    }
    /*===| 自定义功能-右摇杆向下 |===*/
    else if (Remote.Right_Y < -0.8f && Remote_Last.Right_Y > -0.8f) {
      RoboControl_Struct.If_Enable_Leg = 1;
      //            Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_OFF);
    }
  }

  // static uint8_t Status = 0;
  if (Remote_PressSingle_Custom_R) {
    if (RoboControl_Struct.auto_up_flag == 0) {
      Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SuperCap_ON);
      RoboControl_Struct.auto_up_flag = 1;
    }

    else
      RoboControl_Struct.auto_up_flag = 0;

    //        Status++;
    //        if(Status > 2)
    //        {
    //            Status = 0;
    //        }
  }

  //    if(Remote_Press_Custom_R)
  //    {
  //        if(Status == 0)
  //        {
  //            RoboControl_Struct.Robo_Target_Pitch1 = -3.316390f;
  //            RoboControl_Struct.Robo_Target_Pitch2 = -1.323830f;
  //        }
  //        else if(Status == 1)
  //        {
  //            RoboControl_Struct.Robo_Target_Leg_Angle = (1) * DEG_TO_RAD;
  //        }
  //        else if(Status == 2)
  //        {
  //            RoboControl_Struct.Robo_Target_Pitch1 = 0.872400f;
  //            RoboControl_Struct.Robo_Target_Pitch2 = 0.421500f;
  //        }
  //    }
}

/**
 * @brief 键盘控制
 */
void KeyControl_Float(void) {
  /*===| 底盘和云台运动控制 |===*/
  RoboControl_Struct.Robo_Target_Vx =
      Robo_Vx_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f *
      (Remote.Keyboard_D - Remote.Keyboard_A);
  RoboControl_Struct.Robo_Target_Vy =
      Robo_Vy_MaxSpeed * RoboControl_Struct.Chassis_Speed_Level / 5.0f *
      (Remote.Keyboard_W - Remote.Keyboard_S);
  RoboControl_Struct.Robo_Target_Wz = Robo_Vx_MaxSpeed *
                                      RoboControl_Struct.Chassis_Speed_Level /
                                      5.0f * Remote.Mouse_Vx / 2.0f;
  RoboControl_Struct.Robo_Target_Leg_Angle +=
      (Robo_Task_Dt * 90 * (Remote.Keyboard_R - Remote.Keyboard_F)) *
      DEG_TO_RAD;
}
void KeyControl_Bool(void) {

  if (Remote_Press_Ctrl && Remote_Press_Q &&
      Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad >=
          -1.693234f) //向左存矿
  {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (140.5) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_Yaw,
                          (RoboControl_Struct.number * 200.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.717669f,
                          &RoboControl_Struct.Robo_Target_Pitch1,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.018329f,
                          &RoboControl_Struct.Robo_Target_Pitch2,
                          (RoboControl_Struct.number * 50.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (-3.0) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J4,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-55.9) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-3.1) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J6,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Acc_Slow((15.2f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
             (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD, Robo_Task_Dt);
  } else if (Remote_Press_Ctrl && Remote_Press_Q &&
             Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad <
                 -1.693234f) {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-19.1) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
  }

  if (Remote_Press_Ctrl && Remote_Press_E &&
      Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad >=
          -1.728141f) //向右存矿
  {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (-168.2) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_Yaw,
                          (RoboControl_Struct.number * 200.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.749085f,
                          &RoboControl_Struct.Robo_Target_Pitch1,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, -0.049739f,
                          &RoboControl_Struct.Robo_Target_Pitch2,
                          (RoboControl_Struct.number * 50.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (36.7) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J4,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-54.3) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-14.8) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J6,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Acc_Slow((-1.9f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
             (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD, Robo_Task_Dt);
  } else if (Remote_Press_Ctrl && Remote_Press_E &&
             Gimbal_Control_Struct.Pitch1.dev->data.Total_Angle_Rad <
                 -1.728141f) {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-33.8) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
  }

  if (Remote_Press_Shift && Remote_Press_Q &&
      Robo_Clap_Angle_Rad() > GIMBAL_CLAP_MID_RAD) //向左取矿
  {

    Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (137.1) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_Yaw,
                          (RoboControl_Struct.number * 170.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.860786f,
                          &RoboControl_Struct.Robo_Target_Pitch1,
                          (RoboControl_Struct.number * 110.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.150974f,
                          &RoboControl_Struct.Robo_Target_Pitch2,
                          (RoboControl_Struct.number * 50.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (11.8) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J4,
                          (RoboControl_Struct.number * 110.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-40.0) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-3.1) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J6,
                          (RoboControl_Struct.number * 110.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Acc_Slow((27.0f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
             (RoboControl_Struct.number * 120.0f) * DEG_TO_RAD, Robo_Task_Dt);
  } else if (Remote_Press_Shift && Remote_Press_Q &&
             Robo_Clap_Angle_Rad() <= GIMBAL_CLAP_MID_RAD) {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-85) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
  }

  if (Remote_Press_Shift && Remote_Press_E &&
      Robo_Clap_Angle_Rad() > GIMBAL_CLAP_MID_RAD) //向右取矿
  {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_YAW, (-180.4) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_Yaw,
                          (RoboControl_Struct.number * 200.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH1, -1.967251f,
                          &RoboControl_Struct.Robo_Target_Pitch1,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_PITCH2, 0.208570f,
                          &RoboControl_Struct.Robo_Target_Pitch2,
                          (RoboControl_Struct.number * 50.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J4, (39.5) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J4,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-52.1) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J6, (-10.3) * DEG_TO_RAD,
                          &RoboControl_Struct.Robo_Target_J6,
                          (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD,
                          Robo_Task_Dt);
    Acc_Slow((-1.9f) * DEG_TO_RAD, &RoboControl_Struct.Robo_Target_J7,
             (RoboControl_Struct.number * 100.0f) * DEG_TO_RAD, Robo_Task_Dt);
  } else if (Remote_Press_Shift && Remote_Press_E &&
             Robo_Clap_Angle_Rad() <= GIMBAL_CLAP_MID_RAD) {
    Robo_Move_Target_Axis(GIMBAL_USE_MIT_J5,
                          (-90) * (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          &RoboControl_Struct.Robo_Target_J5,
                          (RoboControl_Struct.number * 100.0f) *
                              (DEG_TO_RAD / GIMBAL_J5_CONTROL_RATIO),
                          Robo_Task_Dt);
  }

  /*===| 按B回到预设位置 |===*/
  if (Remote.Keyboard_B) {
    RoboControl_Struct.Refresh_UI_Flag = 1;
  } else {
    RoboControl_Struct.Refresh_UI_Flag = 0;
  }

  /*===| 按G重启 |===*/
  if (Remote_PressSingle_G) {
    Robo_Restart();
  }
}

/**
 * @brief 关闭机器人
 */
void Robo_Stop(void) {
  RoboControl_Struct.Robo_Enable = 0;

  RoboControl_Struct.Robo_Target_Vx = 0;
  RoboControl_Struct.Robo_Target_Vy = 0;
  RoboControl_Struct.Robo_Target_Wz = 0;
  RoboControl_Struct.Shoot_State = Shoot_State_Off;
  RoboControl_Struct.SuperCap_State = 0;
  RoboControl_Struct.Chassis_State = Chassis_OFF;

  /* 全部控制域失能。本函数只在 Remote_Rx_Task 里调用，遥控断连期间
     每拍都会进来；motor_disable_all 只处理还在使能的设备，不会重复发
     失能帧。别的任务不要直接调用本函数（断链检测只调 Remote_Clear） */
  for (int id = 0; id < (int)MOTOR_GROUP_MAX; id++)
    motor_disable_all((motor_group_id_t)id);

  robo_stop++;
}

static void Robo_Sync_Target_From_Joint(const joint_t *joint, float *target,
                                        float *target_last, float min_rad,
                                        float max_rad) {
  if (joint == NULL || joint->dev == NULL || target == NULL ||
      target_last == NULL || joint->dev->data.Position_Initialized == 0U)
    return;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  float q = joint->dev->data.Total_Angle_Rad;
  if (primask == 0U)
    __enable_irq();
  if (!isfinite(q))
    return;
  float lo = min_rad;
  float hi = max_rad;
  if (joint->limit_enabled != 0U && isfinite(joint->q_min) &&
      isfinite(joint->q_max) && joint->q_min < joint->q_max) {
    lo = joint->q_min;
    hi = joint->q_max;
  }
  Limit_float(&q, hi, lo);
  primask = __get_PRIMASK();
  __disable_irq();
  *target_last = q;
  *target = q;
  if (primask == 0U)
    __enable_irq();
}

/**
 * @brief 重启机器人
 */
void Robo_Restart(void) {
#if MOTOR_DM_READ_MODE
  /* 达妙寄存器读取模式：整机保持失能，遥控拨档也不拉起任何电机
     （见 Motor_DM_read.h） */
  return;
#endif

  /*===|
   * 重启时同步各关节当前位置与滤波历史（均按软限位限幅），避免无轨迹关节跳变
   * |===*/
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.Yaw,
                              &RoboControl_Struct.Robo_Target_Yaw,
                              &RoboControl_Struct.Robo_Target_Yaw_Last,
                              GIMBAL_YAW_MIN_RAD, GIMBAL_YAW_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.Pitch1,
                              &RoboControl_Struct.Robo_Target_Pitch1,
                              &RoboControl_Struct.Robo_Target_Pitch1_Last,
                              GIMBAL_PITCH1_MIN_RAD, GIMBAL_PITCH1_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.Pitch2,
                              &RoboControl_Struct.Robo_Target_Pitch2,
                              &RoboControl_Struct.Robo_Target_Pitch2_Last,
                              GIMBAL_PITCH2_MIN_RAD, GIMBAL_PITCH2_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.J4,
                              &RoboControl_Struct.Robo_Target_J4,
                              &RoboControl_Struct.Robo_Target_J4_Last,
                              GIMBAL_J4_MIN_RAD, GIMBAL_J4_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.J5,
                              &RoboControl_Struct.Robo_Target_J5,
                              &RoboControl_Struct.Robo_Target_J5_Last,
                              GIMBAL_J5_MIN_RAD, GIMBAL_J5_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.J6,
                              &RoboControl_Struct.Robo_Target_J6,
                              &RoboControl_Struct.Robo_Target_J6_Last,
                              GIMBAL_J6_MIN_RAD, GIMBAL_J6_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.J7,
                              &RoboControl_Struct.Robo_Target_J7,
                              &RoboControl_Struct.Robo_Target_J7_Last,
                              GIMBAL_J7_MIN_RAD, GIMBAL_J7_MAX_RAD);
  Robo_Sync_Target_From_Joint(&Gimbal_Control_Struct.Clap,
                              &RoboControl_Struct.Robo_Target_Clap,
                              &RoboControl_Struct.Robo_Target_Clap_Last,
                              GIMBAL_CLAP_MIN_RAD, GIMBAL_CLAP_MAX_RAD);
  Robo_Limit_Arm_Targets();
  RoboControl_Struct.clap_flag =
      (RoboControl_Struct.Robo_Target_Clap <= GIMBAL_CLAP_MID_RAD) ? 1U : 0U;
  RoboControl_Struct.Robo_Target_Leg_Angle = (0) * DEG_TO_RAD;
  RoboControl_Struct.Robo_Target_Leg_Angle_Last = (0) * DEG_TO_RAD;
  /*===| 云台电机清除错误 |===*/

  /*===| 默认模块状态 |===*/
  RoboControl_Struct.Chassis_State = Chassis_STATIC;
  RoboControl_Struct.Shoot_State = Shoot_State_Off;
  RoboControl_Struct.Gimbal_State = Gimbal_State_Normal;
  RoboControl_Struct.En_MODE_Flag_2 = 0;
  RoboControl_Struct.En_MODE_Flag_3 = 0;

  /* 全部控制域使能（已使能的设备 motor_enable_all 会跳过） */
  for (int id = 0; id < (int)MOTOR_GROUP_MAX; id++)
    motor_enable_all((motor_group_id_t)id);

  RoboControl_Struct.Robo_Enable = 1;
}

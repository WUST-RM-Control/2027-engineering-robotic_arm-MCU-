#ifndef __Configuration__
#define __Configuration__

////////////////////////////////////////////////////////////////////
//                                                               //
// 修改了CANID后接收数据不用动，需要在发送函数处根据ID重新排序 //
//                                                               //
////////////////////////////////////////////////////////////////////
/*===| 底盘电机通信相关定义 |===*/
#define Chassis_Motor_CAN hfdcan1            //底盘CAN
#define Chassis_Motor_Send_CAN_ID 0x200      //底盘电机CAN发送ID
#define Chassis_Motor1_Feedback_CAN_ID 0x201 //底盘电机1CAN反馈ID
#define Chassis_Motor2_Feedback_CAN_ID 0x202 //底盘电机2CAN反馈ID
#define Chassis_Motor3_Feedback_CAN_ID 0x203 //底盘电机3CAN反馈ID
#define Chassis_Motor4_Feedback_CAN_ID 0x204 //底盘电机4CAN反馈ID

/*===| 云台电机通信相关定义 |===*/
#define Gimbal_Pitch_CAN hfdcan3           // Pitch_使用的CAN
#define Gimbal_Pitch_Send_CAN_ID 0x1FE     // Pitch_CAN发送ID
#define Gimbal_Pitch_Feedback_CAN_ID 0x206 // Pitch_CAN反馈ID

#define Gimbal_Yaw_CAN hfdcan2           // Yaw_使用的CAN
#define Gimbal_Yaw_Send_CAN_ID 0x3FE     // Yaw_CAN发送ID
#define Gimbal_Yaw_Feedback_CAN_ID 0x301 // Yaw_CAN反馈ID

/*===| 发射电机通信相关定义 |===*/
#define Shoot_Fric_First_CAN hfdcan3                  // Fric_使用的CAN
#define Shoot_Fric_First_Send_CAN_ID 0x200            // Fric_CAN发送ID
#define Shoot_Fric_First_Right_Feedback_CAN_ID 0x201  //前右Fric_CAN反馈ID
#define Shoot_Fric_First_Left_Feedback_CAN_ID 0x202   //前左Fric_CAN反馈ID
#define Shoot_Fric_First_Middle_Feedback_CAN_ID 0x203 //前中Fric_CAN反馈ID

#define Shoot_Fric_Second_CAN hfdcan3                  // Fric_使用的CAN
#define Shoot_Fric_Second_Send_CAN_ID 0x1FF            // Fric_CAN发送ID
#define Shoot_Fric_Second_Right_Feedback_CAN_ID 0x206  //前右Fric_CAN反馈ID
#define Shoot_Fric_Second_Left_Feedback_CAN_ID 0x207   //前左Fric_CAN反馈ID
#define Shoot_Fric_Second_Middle_Feedback_CAN_ID 0x208 //前中Fric_CAN反馈ID

#define Shoot_Trigger_CAN hfdcan2           // Trigger_使用的CAN
#define Shoot_Trigger_Send_CAN_ID 0x200     // Trigger_CAN发送ID
#define Shoot_Trigger_Feedback_CAN_ID 0x204 // Trigger_CAN反馈ID
/*===| 超电通信相关定义 |==*/
#define SuperCap_CAN hfdcan1           // hcan1
#define SuperCap_Control_CAN_ID 0x030  //超电控制CANID
#define SuperCap_FeedBack_CAN_ID 0x031 //超电反馈CANID

/*===| 陀螺仪通信相关定义 |==*/
#define IMU_CAN hfdcan3           // hcan2
#define IMU_Control_CAN_ID 0x001  // IMU控制CANID
#define IMU_FeedBack_CAN_ID 0x002 // IMU反馈CANID

#define Buzzer_TIM htim12
#define Buzzer_TIM_CHANNAL TIM_CHANNEL_2
#define Key_GPIO_Port GPIOA
#define Key_Pin GPIO_PIN_15

/*===| 数学运算定义 |===*/
#define PI_to_Degree (180.0f / PI)
#define Degree_to_PI (PI / 180.0f)

/*===| 电机定义 |===*/
#define Motor_3508_Reduction 19.2032f
#define Motor_2006_Reduction 36.0f
#define Motor_S3508_Reduction 15.7647f

/*===| 底盘相关参数定义 |===*/
#define Chassis_R_Distance 0.196f //轮子到底盘中心距离 根号(a2+b2)
#define Chassis_Wheel_Radius (0.166f / 2.0f) //轮半径
#define Chassis_RPM_to_m_s                                                     \
  (2 * PI * Chassis_Wheel_Radius / 60.0f /                                     \
   Motor_S3508_Reduction)      //底盘RPM转换成m/s的系数
#define Robo_Vx_MaxSpeed 5.0f  //机器最大X速度
#define Robo_Vy_MaxSpeed 5.0f  //机器最大Y速度
#define Robo_Wz_MaxSpeed 10.0f //机器最大Z角速度

#define Chassis_Acc 8.0f  //底盘加速度
#define Chassis_Dec 10.0f //底盘减速度

/*===| 云台相关参数定义 |===*/
#define Gimbal_Median_Yaw 0.0f   //云台朝前时Yaw电机的编码值
#define Gimbal_Median_Pitch 0.0f //云台水平时Pitch电机的角度

/*===| 发射相关参数定义 |===*/
#define Fric_Acc 0.1f     //摩擦轮加速度
#define Fric_Radius 0.03f //摩擦轮半径
#define Fric_RPM_to_m_s                                                        \
  (2 * PI * Fric_Radius / 60.0f) //摩擦轮转速(RPM)转线速度(m/s)
#define Triger_Reduction (Motor_2006_Reduction * 55 / 17) //拨弹轮减速比

/* 控制内部：rad、rad/s、s；协议/显示边界才使用这些换算。 */
#define CONTROL_PI 3.14159265358979323846f
#define CONTROL_TWO_PI (2.0f * CONTROL_PI)
#define DEG_TO_RAD (CONTROL_PI / 180.0f)
#define RAD_TO_DEG (180.0f / CONTROL_PI)
#define RPM_TO_RAD_S (CONTROL_TWO_PI / 60.0f)
#define RAD_S_TO_RPM (60.0f / CONTROL_TWO_PI)

#endif
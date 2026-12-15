/**
 * @file    robot_params.h
 * @brief   机械臂与底盘/云台机械参数、减速比、限位及控制默认参数（统一 SI 单位）
 */
#ifndef __ROBOT_PARAMS_H__
#define __ROBOT_PARAMS_H__

#include "math_utils.h"

/*===| 电机减速比参数 |===*/
#define ROBOT_MOTOR_3508_REDUCTION 19.2032f
#define ROBOT_MOTOR_2006_REDUCTION 36.0f
#define ROBOT_MOTOR_S3508_REDUCTION 15.7647f
#define ROBOT_TRIGGER_REDUCTION (ROBOT_MOTOR_2006_REDUCTION * 55.0f / 17.0f)

/*===| 底盘物理与速度默认值（SI：m, m/s, rad/s, m/s^2） |===*/
#define ROBOT_CHASSIS_R_DISTANCE_M 0.196f
#define ROBOT_CHASSIS_WHEEL_RADIUS_M (0.166f / 2.0f)
#define ROBOT_CHASSIS_RPM_TO_MPS                                               \
  (CONTROL_TWO_PI * ROBOT_CHASSIS_WHEEL_RADIUS_M / 60.0f /                     \
   ROBOT_MOTOR_S3508_REDUCTION)

#define ROBOT_VX_MAX_MPS 5.0f
#define ROBOT_VY_MAX_MPS 5.0f
#define ROBOT_WZ_MAX_RAD_S 10.0f
#define ROBOT_CHASSIS_ACC_MPS2 8.0f
#define ROBOT_CHASSIS_DEC_MPS2 10.0f

/*===| 云台默认零位参数 |===*/
#define ROBOT_GIMBAL_MEDIAN_YAW_RAD 0.0f
#define ROBOT_GIMBAL_MEDIAN_PITCH_RAD 0.0f

/*===| 发射机构物理默认参数 |===*/
#define ROBOT_FRIC_ACC 0.1f
#define ROBOT_FRIC_RADIUS_M 0.03f
#define ROBOT_FRIC_RPM_TO_MPS (CONTROL_TWO_PI * ROBOT_FRIC_RADIUS_M / 60.0f)

/*===| 7 轴协作机械臂结构默认值 |===*/
#define ROBOT_ARM_AXIS_COUNT 7U
#define ROBOT_ARM_CTRL_FREQ_HZ 1000U
#define ROBOT_ARM_CTRL_DT_S (1.0f / (float)ROBOT_ARM_CTRL_FREQ_HZ)

#endif /* __ROBOT_PARAMS_H__ */

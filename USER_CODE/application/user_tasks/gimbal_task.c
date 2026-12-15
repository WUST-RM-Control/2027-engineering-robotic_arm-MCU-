/**
 * @file    gimbal_task.c
 * @brief   7 轴协作机械臂 / 云台实时主控制环任务入口
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : GimbalHandle / Gimbal_Task
 *          - 优先级      : osPriorityRealtime (48)
 *          - 栈空间      : 1024 * 4 Bytes
 *          - 周期/触发源 : 1 kHz（1 ms osal_delay_until_ms；当前控制器与电机表未装配，挂起待命）
 *          - WCET 预算   : <= 300 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "board_hardware.h"
#include "motor_init.h"

#if BOARD_ENABLE_ARM_CTRL
#define GIMBAL_CTRL_PERIOD_MS 1U
#endif

void Gimbal_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

#if BOARD_ENABLE_ARM_CTRL
  uint32_t last_wake_ms = osal_time_ms();

  for (;;) {
    /* 主控制环标准流：锁存反馈 -> srv/ 规划与 joint_calc -> motor_set_value -> 提交下发 */
    motor_commit_all(MOTOR_GROUP_GIMBAL);
    osal_delay_until_ms(&last_wake_ms, GIMBAL_CTRL_PERIOD_MS);
  }
#else
  /* 电机设备表与 RoboControl.c 尚未启用：高优先级线程阻塞挂起避免空唤醒 */
  for (;;) {
    (void)osal_flag_wait(0x01UL, OSAL_WAIT_FOREVER);
  }
#endif
}

#ifndef PBD_TEACH_H
#define PBD_TEACH_H

#include <stdint.h>

/* 示教状态和夹爪状态编码写入 v5 日志，枚举值保留给回放阶段扩展。 */
typedef enum {
  ARM_MODE_IDLE = 0,
  ARM_MODE_TELEOP = 1,
  ARM_MODE_TEACH = 2,
  ARM_MODE_HOLD = 3,
  ARM_MODE_HOMING = 4,
  ARM_MODE_PLAYBACK = 5,
  ARM_MODE_FAULT_HOLD = 6,
} arm_work_mode_t;

typedef enum {
  PBD_CLAP_OPEN = 0,
  PBD_CLAP_CLOSING,
  PBD_CLAP_GRASP_HOLD,
  PBD_CLAP_EMPTY,
  PBD_CLAP_FAULT,
} pbd_clap_state_t;

typedef enum {
  PBD_ERR_NONE = 0,
  PBD_ERR_GRASP_EMPTY,
  PBD_ERR_GRASP_TIMEOUT,
  PBD_ERR_GRASP_LOST,
  PBD_ERR_FEEDBACK,
  PBD_ERR_TRAJ_INVALID,
  PBD_ERR_TRACK_ERROR,
} pbd_teach_error_t;

/* 角度为控制坐标 rad，力矩为电机侧 N·m。每次进入示教时锁存配置。 */
typedef struct {
  float clap_empty_guard_rad; /* 闭合向高角度，达到此阈值进入空抓或脱落判定。 */
  float clap_confirm_min_rad;
  float clap_confirm_max_rad;
  float clap_torque_nm;
} pbd_teach_config_t;

typedef struct {
  uint32_t now_ms;
  float clap_q;
  float clap_v;
  uint8_t enabled, neutral_mode, teach_requested, toggle_clap;
  uint8_t arm_healthy, arm_still, clap_healthy;
} pbd_teach_input_t;

typedef struct {
  pbd_teach_config_t config;
  arm_work_mode_t mode;
  pbd_clap_state_t clap;
  pbd_teach_error_t error;
  float settle_q_min, settle_q_max;
  uint32_t close_start_ms, settle_start_ms, noisy_start_ms, lost_start_ms;
  uint8_t episode_id, settling, noisy, losing;
  uint8_t grip_requested;
} pbd_teach_t;

/* 推进示教和持握状态。时间使用可回绕的单调毫秒计数。 */
void Pbd_Teach_Step(pbd_teach_t *teach, const pbd_teach_config_t *config,
                    const pbd_teach_input_t *input);

#endif

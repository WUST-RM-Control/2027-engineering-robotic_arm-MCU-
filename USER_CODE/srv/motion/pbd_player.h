/**
 * @file pbd_player.h
 * @brief 示教再现轨迹播放器（纯 SI 状态机：归位规划、C^2 五次插值、抓握判稳、防脱落与跟踪看门狗）
 */

#ifndef PBD_PLAYER_H
#define PBD_PLAYER_H

#include "pbd_teach.h"
#include "pbd_traj_data.h"
#include "quintic_traj.h"
#include <stdint.h>

typedef enum {
  PBD_PLAYER_IDLE = 0,
  PBD_PLAYER_HOMING = 1,
  PBD_PLAYER_STEP_SPLINE = 2,
  PBD_PLAYER_STEP_GRASP = 3,
  PBD_PLAYER_STEP_RELEASE = 4,
  PBD_PLAYER_COMPLETED = 5,
  PBD_PLAYER_ABORTED = 6,
  PBD_PLAYER_FAULT = 7,
} pbd_player_state_t;

typedef struct {
  float q_min[PBD_TRAJ_AXES];
  float q_max[PBD_TRAJ_AXES];
  float v_max[PBD_TRAJ_AXES];
  float a_max[PBD_TRAJ_AXES];
  float homing_min_duration_s;
  float homing_speed_scale;   /* 归位速度倍率 (0, 1] */
  float homing_track_tol_rad; /* 归位阶段七轴跟踪误差上限 [rad] */
  float speed_scale_override; /* 0 = 按步骤默认倍率；> 0 时强制覆盖 (0, 1] */
  float clap_empty_guard_rad; /* 夹爪空抓/脱落警戒角 [rad] */
  float clap_open_tol_rad;    /* 松爪到位判稳容差 [rad] */
} pbd_player_config_t;

typedef struct {
  uint32_t now_ms;
  uint32_t dt_us; /* 本步控制周期 [us]（通常 1000） */
  float q_meas[PBD_TRAJ_AXES];
  float clap_q;
  float clap_v;
  uint8_t enabled;     /* 1 = 整机使能且非 C 档/非校零 */
  uint8_t play_active; /* 1 = 播放开关持续有效（S 档且 Wheel > 0.6） */
  uint8_t arm_healthy;
  uint8_t clap_healthy;
} pbd_player_input_t;

typedef struct {
  arm_work_mode_t arm_mode;
  pbd_clap_state_t clap_state;
  pbd_teach_error_t error;
  uint8_t phase_id;
  uint8_t arm_active;        /* 1 = 本拍由播放器接管七轴外部参考 */
  uint8_t dynamic_ff_active; /* 1 = 使能 RNEA 动态前馈 */
  uint8_t grip_requested;    /* 1 = 请求夹爪闭合/持握，0 = 请求张开 */
  float clap_target_rad;
  float clap_torque_nm;
  float q_ref[PBD_TRAJ_AXES];
  float v_ref[PBD_TRAJ_AXES];
  float a_ref[PBD_TRAJ_AXES];
} pbd_player_output_t;

typedef struct {
  const pbd_trajectory_t *traj;
  pbd_player_state_t state;
  pbd_clap_state_t clap;
  pbd_teach_error_t error;
  uint16_t step_idx;
  uint16_t knot_cursor;
  uint64_t play_time_us;
  quintic_seg7_t active_seg;
  float q_ref[PBD_TRAJ_AXES];
  float v_ref[PBD_TRAJ_AXES];
  float a_ref[PBD_TRAJ_AXES];
  float settle_q_min;
  float settle_q_max;
  uint32_t step_start_ms;
  uint32_t settle_start_ms;
  uint32_t noisy_start_ms;
  uint32_t lost_start_ms;
  uint8_t settling;
  uint8_t noisy;
  uint8_t losing;
  uint8_t grasp_confirmed;
} pbd_player_t;

/**
 * @brief 按与上位机一致的 FNV-1a 32 位算法计算当前固件与 URDF 期望指纹
 */
uint32_t pbd_player_expected_model_hash32(uint32_t urdf_hash32,
                                          const float zero_offsets[8]);

/**
 * @brief 上电或启动前全量校验 Flash 轨迹头部、模型指纹、包络限幅及节点连续性
 * @return 0 校验通过；-1 校验失败（安全阻止启动）
 */
int pbd_player_precheck(const pbd_trajectory_t *traj,
                        uint32_t expected_model_hash32,
                        const pbd_player_config_t *cfg);

/**
 * @brief 重置播放器到 IDLE（安全复位，绝不自动恢复未完成轨迹）
 */
void pbd_player_reset(pbd_player_t *player);

/**
 * @brief 校验轨迹并从当前姿态规划 C^2 五次归位段后进入 HOMING
 * @return 0 成功；-1 失败并置 player->state = PBD_PLAYER_FAULT / PBD_ERR_TRAJ_INVALID
 */
int pbd_player_start(pbd_player_t *player, const pbd_trajectory_t *traj,
                     uint32_t expected_model_hash32,
                     const pbd_player_config_t *cfg,
                     const float q_meas[PBD_TRAJ_AXES], float clap_q,
                     uint32_t now_ms);

/**
 * @brief 推进播放器状态机与五次插值参考（每 1 ms 拍调用一次）
 */
void pbd_player_step(pbd_player_t *player, const pbd_player_config_t *cfg,
                     const pbd_player_input_t *in, pbd_player_output_t *out);

#endif /* PBD_PLAYER_H */

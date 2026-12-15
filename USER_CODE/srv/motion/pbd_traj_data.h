/**
 * @file pbd_traj_data.h
 * @brief 示教再现 Flash const 轨迹数据契约与模型指纹定义（由上位机自动生成）
 */

#ifndef PBD_TRAJ_DATA_H
#define PBD_TRAJ_DATA_H

#include <stdint.h>

#define PBD_TRAJ_MAGIC 0x50424431UL /* "PBD1" */
#define PBD_TRAJ_AXES 7U
#define PBD_URDF_HASH32 0x7E696741UL
#define PBD_MODEL_HASH32 0x0FFA664CUL

typedef enum {
  PBD_ACTION_SPLINE = 0,      /* 执行五次 Hermite 样条段 */
  PBD_ACTION_GRASP_CLOSE = 1, /* 原地保持臂体，夹爪闭合并按角度窗判稳 */
  PBD_ACTION_RELEASE = 2,     /* 原地保持臂体，夹爪张开并判稳释放 */
} pbd_action_type_t;

typedef enum {
  PBD_PHASE_APPROACH = 0,
  PBD_PHASE_GRASP = 1,
  PBD_PHASE_INSERT = 2,
  PBD_PHASE_RELEASE = 3,
} pbd_phase_id_t;

typedef struct {
  float t_start_s;
  float duration_s;
  float q[PBD_TRAJ_AXES];
  float v[PBD_TRAJ_AXES];
  float a[PBD_TRAJ_AXES];
} pbd_knot_t;

typedef struct {
  uint8_t action_type;
  uint8_t phase_id;
  uint16_t knot_offset;
  uint16_t knot_count;
  float clap_target_rad;
  float clap_confirm_min_rad;
  float clap_confirm_max_rad;
  float clap_torque_nm;
  float speed_scale_default;
  float track_tol_rad;
} pbd_step_t;

typedef struct {
  uint32_t magic;
  uint32_t model_hash32;
  uint16_t step_count;
  uint16_t total_knots;
  float max_v[PBD_TRAJ_AXES];
  float max_a[PBD_TRAJ_AXES];
  const pbd_step_t *steps;
  const pbd_knot_t *knots;
} pbd_trajectory_t;

extern const pbd_trajectory_t g_pbd_demo_traj;

#endif /* PBD_TRAJ_DATA_H */

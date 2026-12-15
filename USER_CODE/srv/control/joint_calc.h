#ifndef __JOINT_CALC_H__
#define __JOINT_CALC_H__

#include "Inertia_scheduling.h"
#include "PID.h"
#include "Stribeck.h"
#include "Trajectory_occurs.h"
#include "motor_core.h"

/* 控制输入统一为 SI；力矩型设备输出 N·m，DJI_LEGACY 仍为电调原始值。 */
typedef enum {
  JOINT_MODE_SPEED = 0, // target: rad/s
  JOINT_MODE_CASCADE,   // target: rad，位置环输出 rad/s
} joint_mode_t;

/* 保留关节初始化使用的类型名；模型参数定义归 common/Stribeck。 */
typedef Stribeck_Params_TypeDef joint_friction_params_t;

/* 控制计算入口一次性锁存反馈；q/v/力矩/序号来自同一个接收快照。
 * 仅关中断复制标量，PID 和 USB 均在临界区外运行。 */
typedef struct {
  float position, velocity, torque, raw_position, estimated_velocity;
  float zero_offset;
  uint32_t control_cycle, feedback_cycle, feedback_count;
  uint8_t online, error, initialized, enabled;
  int8_t temperature;
} joint_feedback_t;

typedef enum {
  JOINT_TRAJ_OFF = 0,          /* 未启用在线轨迹 */
  JOINT_TRAJ_WAIT_INIT = 1,    /* 已配置参数，等待首帧位置反馈 */
  JOINT_TRAJ_OUT_OF_RANGE = 2, /* 实测位置越出硬故障限位，保护置 0 */
  JOINT_TRAJ_READY = 3,        /* 参考轨迹已同步且正常步进/保持 */
} joint_traj_state_t;

typedef struct {
  motor_device_t *dev;
  joint_mode_t mode;
  const float *position_fb; // 可选 rad 反馈；NULL 使用 Total_Angle_Rad
  float q_target;           // 本拍目标：CASCADE 为位置[rad]，SPEED 为速度[rad/s]
  float q_min;              // 目标软限位下限[rad]
  float q_max;              // 目标软限位上限[rad]
  float q_fault_min;        // 实测位置硬故障下限[rad]
  float q_fault_max;        // 实测位置硬故障上限[rad]
  uint8_t limit_enabled;    // 1=启用目标限幅[q_min, q_max]
  uint8_t fault_limit_enabled; // 1=启用独立硬故障限位[q_fault_min, q_fault_max]
  PID_Struct_TypeDef position_pid;
  PID_Struct_TypeDef speed_pid;
  Inertia_Sched_Params_TypeDef inertia_sched;
  Inertia_Sched_State_TypeDef inertia_state;
  uint8_t inertia_sched_enabled;
  joint_friction_params_t friction;
  uint8_t friction_enabled; // joint_t 用 {0} 初始化；未调用 joint_init_friction 时为 0
  float friction_output;    // 本拍摩擦前馈[N·m]，失能时为 0

  /* 轨迹前馈：未调用 joint_init_trajectory 时完全不参与控制。
   * q_ref 用于位置环，v_ref 加到位置环输出后作为速度环目标。 */
  Trajectory_StructTypeDef trajectory;
  float trajectory_dt_s;
  float trajectory_position_ref;
  float trajectory_velocity_ff;
  float trajectory_acceleration_ref;
  uint8_t trajectory_enabled;
  uint8_t trajectory_synced; // 1=已经以有效实测位置完成 Trajectory_Init
  uint8_t trajectory_state;  // joint_traj_state_t

  /* 外部平滑参考（如 PbD 五次插值）直通；未启用时完全不参与控制。 */
  float external_q_ref;
  float external_v_ref;
  float external_a_ref;
  uint8_t external_ref_enabled;

  joint_feedback_t feedback; // 最近一次 joint_calc 使用的实际反馈快照
  uint8_t control_valid;     // 本次 joint_calc 完成；失败时 PID 观察值可能仍是上一拍

  float output;            // 速度 PID + 摩擦补偿，受速度环输出限幅约束
} joint_t;

/* PID 的积分和微分时间基准均为秒；参数直接使用 SI 单位。 */
void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max);
void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max);

/* 配置目标软限位 [q_min, q_max]；成功返回 0 并置 limit_enabled=1。
 * 若尚未单独配置故障硬限位，则轨迹边界同步使用 [q_min, q_max]。 */
int joint_init_limits(joint_t *j, float q_min, float q_max);

/* 可选配置更宽的实测位置硬故障边界 [q_fault_min, q_fault_max]；
 * 允许在软限位外、硬限位内温和拉回工作区，仅在越过硬限位时断输出。 */
int joint_init_fault_limits(joint_t *j, float q_fault_min, float q_fault_max);

/* 成功返回 0 并置 friction_enabled=1；NULL/非法参数/原始输出设备返回 -1 并关闭补偿。
 * 在控制启动前调用；friction_enabled=0 可手动停用，参数保留。 */
int joint_init_friction(joint_t *j, const joint_friction_params_t *params);
float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s);

/* 配置速度环惯量调度并启用速度环条件抗饱和；成功返回 0 并置 inertia_sched_enabled=1。 */
int joint_init_inertia_scheduling(joint_t *j,
                                  const Inertia_Sched_Params_TypeDef *params);
void joint_disable_inertia_scheduling(joint_t *j);
int joint_update_inertia_scheduling(joint_t *j, float j_link_kg_m2,
                                    float dt_s);

/* 配置在线轨迹参数（v_max, a_max, dt_s）并启用轨迹，不依赖此时是否已有反馈。
 * 必须先调用 joint_init_limits()；首帧同步与超限门控在 joint_calc() 内完成。 */
int joint_init_trajectory(joint_t *j, float v_max, float a_max, float dt_s);
void joint_disable_trajectory(joint_t *j);

/* 示教模式欠补偿平滑摩擦辅助：返回 scale * Fc_Nm * tanh(v_meas / v_smooth) */
float joint_teach_friction_comp(const joint_friction_params_t *params,
                                float v_meas, float scale, float v_smooth);

/* 外部平滑参考直通开关与参考写入（仅 CASCADE 有效）；关闭时自动重置内部轨迹同步状态 */
int joint_set_external_ref(joint_t *j, uint8_t enabled);
int joint_set_external_target(joint_t *j, float q_ref, float v_ref,
                              float a_ref);

float joint_calc(joint_t *j);

/* 纯重力漂浮测试专用：原子锁存当前反馈、清零 PID/轨迹/摩擦状态并刷新时基，
 * 仅叠加可选轻粘性阻尼与单向软限位缓冲，使能且初始化有效时置 control_valid=1。 */
float joint_calc_gravity_float(joint_t *j, float viscous_damping,
                               float limit_stiffness, float limit_damping);

/* 显式指定单向软限位墙窗口 [q_wall_min, q_wall_max] 的重力漂浮计算；
 * 供示教模式在不改动电机软限位 q_min/q_max 的前提下提前起墙缓冲。 */
float joint_calc_gravity_float_window(joint_t *j, float viscous_damping,
                                      float q_wall_min, float q_wall_max,
                                      float limit_stiffness,
                                      float limit_damping);

/* 供轨迹/扫频共用同一速度环和摩擦补偿，输入均为 rad/s。
 * control_enabled=0 或设备失能时仍更新 PID 时基，清积分并输出 0。 */
float joint_calc_speed(joint_t *j, float speed_ref_rad_s,
                       float speed_feedback_rad_s, uint8_t control_enabled);
void joint_reset(joint_t *j);
/* 重置在线轨迹同步状态，使下一拍从当前实测位置重新同步起步。 */
void joint_reset_trajectory(joint_t *j);

/*===|==================== 混合 MIT 控制中间层（平行类 joint_mit_t） ====================|===*/
/*  控制律：
 *    电机本地 PD（零 CAN 延迟）：kp_mit * (p_des - q_raw) + kd_mit * (v_des - v)
 *    MCU 侧前馈/补偿（经 tau_ff 下发）：tau_damp_mcu + tau_ext_ff + tau_friction + tau_integral + tau_wall
 *  只通过 motor_core.h 的 motor_set_value_mit() 抽象接口下发，不直接包含特定电机驱动头文件。
 */

typedef enum {
  JOINT_MIT_MODE_TRACK = 0,         /* 混合 MIT 位置轨迹跟踪 */
  JOINT_MIT_MODE_COMPLIANT = 1,     /* 柔顺阻抗模式（缩放阻抗、泄放积分、可选软限位墙） */
  JOINT_MIT_MODE_GRAVITY_FLOAT = 2, /* 纯重力漂浮模式（kp=kd=0、泄放积分、粘性阻尼与软限位墙） */
} joint_mit_mode_t;

typedef struct {
  float p_des;         /* 期望位置（控制坐标，由驱动叠加 Zero_Offset_Rad）[rad] */
  float v_des;         /* 期望速度 [rad/s] */
  float kp_mit;        /* 电机本地 MIT Kp [N·m/rad], [0, 500] */
  float kd_mit;        /* 电机本地 MIT Kd [N·m·s/rad], [0, 5] */
  float tau_ff;        /* 最终下发到驱动的前馈力矩 [N·m] */
  float tau_damp_mcu;  /* MCU 侧补阻尼/漂浮阻尼力矩 [N·m] */
  float tau_integral;  /* 外环平滑有界积分力矩 [N·m] */
  float tau_friction;  /* 参考速度 Stribeck 摩擦前馈 [N·m] */
  float tau_wall;      /* 柔顺/漂浮单向软限位墙力矩 [N·m] */
  float tau_ext_ff;    /* 外部输入前馈（如 RNEA 重力+线束）[N·m] */
  float tau_total_est; /* 含估计电机本地 PD 的预期总力矩 [N·m] */
} joint_mit_cmd_t;

typedef struct {
  motor_device_t *dev;
  const float *position_fb; /* 可选 rad 反馈；NULL 使用 Total_Angle_Rad */
  joint_mit_mode_t mode;

  float q_target;    /* 最近一次限幅后目标位置 [rad] */
  float q_min;       /* 目标软限位下限 [rad] */
  float q_max;       /* 目标软限位上限 [rad] */
  float q_fault_min; /* 实测位置硬故障下限 [rad] */
  float q_fault_max; /* 实测位置硬故障上限 [rad] */
  uint8_t limit_enabled;
  uint8_t fault_limit_enabled;

  /* 基础 MIT 增益与力矩限幅 */
  float base_kp_mit;
  float base_kd_mit;
  float base_kd_mcu;
  float tau_damp_max;  /* MCU 补阻尼独立限幅 [N·m], >= 0 */
  float tau_total_max; /* 预期总力矩与前馈力矩上限 [N·m], > 0 */
  float tau_bleed_s;   /* 切入柔顺/漂浮/失能时积分泄放时间常数 [s], <= 0 立即归零 */
  uint8_t gains_configured;

  /* 柔顺阻抗缩放与漂浮/软墙参数 */
  float kp_scale;              /* [0, 1] 柔顺模式 kp 缩放因子 */
  float kd_scale;              /* [0, 1] 柔顺模式 kd 缩放因子 */
  uint8_t impedance_scale_set; /* 1 = 已显式配置阻抗缩放 */
  float float_viscous_damping; /* 漂浮模式粘性阻尼 [N·m·s/rad], >= 0 */
  float soft_wall_stiffness;   /* 单向软限位墙刚度 [N·m/rad], >= 0 */
  float soft_wall_damping;     /* 单向软限位墙阻尼 [N·m·s/rad], >= 0 */
  float soft_wall_q_min;       /* 可选独立软墙下限 [rad] */
  float soft_wall_q_max;       /* 可选独立软墙上限 [rad] */
  uint8_t soft_wall_bounds_set; /* 1 = 使用独立软墙窗口，否则沿用 [q_min, q_max] */

  /* 混合 MIT 惯量调度（内置 Model_Ratio 与 Ki_outer 缩放） */
  Inertia_Sched_MIT_Params_TypeDef inertia_sched;
  Inertia_Sched_MIT_State_TypeDef inertia_state;
  uint8_t inertia_sched_enabled;

  /* 外环平滑非线性有界积分器 */
  PID_SmoothI_TypeDef integral;

  /* 参考速度 Stribeck 摩擦前馈 */
  joint_friction_params_t friction;
  uint8_t friction_enabled;

  /* 下游同窗 FIR 平滑梯形轨迹（含外部 C² 参考直通旁路） */
  Trajectory_Smoothed_StructTypeDef trajectory;
  float trajectory_dt_s;
  float trajectory_position_ref;
  float trajectory_velocity_ff;
  float trajectory_acceleration_ref;
  float external_q_ref;
  float external_v_ref;
  float external_a_ref;
  uint8_t trajectory_enabled;
  uint8_t trajectory_synced;
  uint8_t trajectory_state; /* joint_traj_state_t */
  uint8_t external_ref_enabled;

  /* MCU 补阻尼速度误差可选一阶低通滤波器 */
  float damp_lpf_tau_s;
  float damp_vel_err_filt;
  uint8_t damp_lpf_initialized;

  /* 原子锁存反馈与输出状态 */
  joint_feedback_t feedback;
  int32_t feedback_round; /* 锁存反馈圈数：MIT 下发前强门控 Round == 0 */
  uint8_t control_valid;
  uint8_t fault_latched; /* 1 = 本拍因未初始化/Round!=0/越限/非有限值安全置 0 */

  joint_mit_cmd_t cmd;
  float output; /* 等同 cmd.tau_ff，便于观察 */
} joint_mit_t;

/* 初始化混合 MIT 基础参数与力矩预算；成功返回 0，参数非法返回 -1。 */
int joint_init_MIT(joint_mit_t *jm, motor_device_t *dev, float kp_mit,
                   float kd_mit, float kd_mcu, float tau_damp_max,
                   float tau_total_max);

int joint_mit_init_limits(joint_mit_t *jm, float q_min, float q_max);
int joint_mit_init_fault_limits(joint_mit_t *jm, float q_fault_min,
                                float q_fault_max);

/* 配置等权滑动平均或自定义权重 FIR 平滑梯形轨迹（1 <= fir_taps <= FIR_MAX_TAPS）。 */
int joint_mit_init_trajectory(joint_mit_t *jm, float v_max, float a_max,
                              float dt_s, uint16_t fir_taps);
int joint_mit_init_trajectory_weights(joint_mit_t *jm, float v_max, float a_max,
                                      float dt_s, const float *weights,
                                      uint16_t fir_taps);
void joint_mit_disable_trajectory(joint_mit_t *jm);

int joint_mit_init_friction(joint_mit_t *jm,
                            const joint_friction_params_t *params);

int joint_mit_init_inertia_scheduling(
    joint_mit_t *jm, const Inertia_Sched_MIT_Params_TypeDef *params);
void joint_mit_disable_inertia_scheduling(joint_mit_t *jm);
int joint_mit_update_inertia_scheduling(joint_mit_t *jm, float j_link_kg_m2,
                                        float dt_s);

int joint_mit_init_integral(joint_mit_t *jm, float ki, float e0, float i_max,
                            float tau_bleed_s);
int joint_mit_init_damping_lpf(joint_mit_t *jm, float lpf_tau_s);

int joint_mit_set_mode(joint_mit_t *jm, joint_mit_mode_t mode);
int joint_mit_set_impedance_scale(joint_mit_t *jm, float kp_scale,
                                  float kd_scale);
int joint_mit_set_gravity_float(joint_mit_t *jm, float viscous_damping,
                                float wall_stiffness, float wall_damping);
/* 配置或清除独立单向软墙窗口（如示教提前起墙），不影响 TRACK 模式 q_min/q_max。 */
int joint_mit_set_soft_wall_bounds(joint_mit_t *jm, float q_min, float q_max);
void joint_mit_clear_soft_wall_bounds(joint_mit_t *jm);
int joint_mit_set_external_ref(joint_mit_t *jm, uint8_t enabled);
/* 写入混合 MIT 外部直通参考（同步更新 q_target 供限幅/监控）；越出软限位或非有限返回 -1。 */
int joint_mit_set_external_target(joint_mit_t *jm, float q_ref, float v_ref,
                                  float a_ref);

void joint_mit_reset(joint_mit_t *jm);

/* 执行单步混合 MIT 控制计算（原子锁存 -> 安全门检 -> 轨迹/参考 -> 调度/摩擦/补阻尼/积分 -> cmd）；
 * 仅计算不下发，返回 jm->cmd.tau_ff。 */
float joint_calc_MIT(joint_mit_t *jm, float q_target, float v_target_ext,
                     float tau_ext_ff, float dt_s);

/* 支持透传外部加速度前馈 a_target_ext 的混合 MIT 控制计算（供外部 C^2 参考直通使用） */
float joint_calc_MIT_ext(joint_mit_t *jm, float q_target, float v_target_ext,
                         float a_target_ext, float tau_ext_ff, float dt_s);

/* 通过 motor_set_value_mit() 统一提交本拍 MIT 指令；未就绪/失能下发全 0 帧以维持反馈。 */
static inline int joint_submit_MIT(joint_mit_t *jm) {
  if (jm == NULL || jm->dev == NULL)
    return -1;
  if (jm->control_valid == 0U || jm->feedback.enabled == 0U ||
      jm->dev->enabled == 0U) {
    return motor_set_value_mit(jm->dev, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  }
  return motor_set_value_mit(jm->dev, jm->cmd.p_des, jm->cmd.v_des,
                             jm->cmd.kp_mit, jm->cmd.kd_mit, jm->cmd.tau_ff);
}

/* DWT 计时兼容包装（自 common/PID.c 迁出，保持 common 层零硬件依赖） */
void PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target,
                            float Feedback);
void PID_Incress_Calculate(PID_Struct_TypeDef *PID_Struct, float Target,
                           float Feedback);

#endif

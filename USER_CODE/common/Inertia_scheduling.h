#ifndef INERTIA_SCHEDULING_H
#define INERTIA_SCHEDULING_H

#include "PID.h"
#include <stddef.h>
#include <stdint.h>

#define INERTIA_SCHED_NQ 7U

/* 速度环惯量调度参数（全部采用 SI 单位）：
 *   J_eff(q) = J_Armature + M_jj(q)
 *   alpha    = clamp(LPF(J_eff) / J_Ref, Alpha_Min, Alpha_Max)
 *   Kp(q) = alpha * Kp_Base, Ki(q) = alpha * Ki_Base, Kd(q) = alpha * Kd_Base
 * 外环位置 Kp 与速度 Kf 不随惯量缩放，保持速度闭环等效带宽与外环裕度一致。 */
typedef struct {
  float J_Armature;   /* 电机转子 + 减速器折算惯量 [kg·m²], >= 0 */
  float J_Ref;        /* 基准增益对应的参考总惯量 [kg·m²], > 0 */
  float Alpha_Min;    /* 缩放因子下限, > 0 且 <= Alpha_Max */
  float Alpha_Max;    /* 缩放因子上限, >= Alpha_Min */
  float Kp_Base;      /* 对应 J_Ref 的速度环基准 Kp [N·m/(rad/s)], >= 0 */
  float Ki_Base;      /* 对应 J_Ref 的速度环基准 Ki [N·m/rad], >= 0 */
  float Kd_Base;      /* 对应 J_Ref 的速度环基准 Kd [N·m·s/(rad/s)], >= 0 */
  float Filter_Tau_S; /* 有效惯量一阶低通时间常数 [s], >= 0 (0=不滤波) */
} Inertia_Sched_Params_TypeDef;

typedef struct {
  float j_link;        /* 当前输入连杆惯量 M_jj(q) [kg·m²] */
  float j_eff;         /* 总有效惯量 J_Armature + j_link [kg·m²] */
  float j_filtered;    /* 低通滤波后的有效惯量 [kg·m²] */
  float alpha_raw;     /* 限幅前 j_filtered / J_Ref */
  float alpha;         /* 限幅后调度因子 [Alpha_Min, Alpha_Max] */
  float kp;            /* 当前调度后的速度环 Kp */
  float ki;            /* 当前调度后的速度环 Ki */
  float kd;            /* 当前调度后的速度环 Kd */
  uint8_t initialized; /* 1=已完成首次有效初始化 */
  uint8_t valid;       /* 1=最近一次更新有效 */
} Inertia_Sched_State_TypeDef;

/* 参数全部有限且满足 J_Armature>=0, J_Ref>0, 0<Alpha_Min<=Alpha_Max,
 * Kp/Ki/Kd_Base>=0, Filter_Tau_S>=0 时返回 1。 */
uint8_t Inertia_Sched_Params_Valid(const Inertia_Sched_Params_TypeDef *params);

/* 基于 v1_1v1_2_static_calib.urdf 生成的 C99 单精度 CRBA 对角惯量核，顺序为
 * Yaw, Pitch1, Pitch2, J4, J5, J6, J7 [rad] -> M_jj(q) [kg·m²]。
 * 成功返回 0；输入为空或含非有限值时将 m_diag 置 0 并返回 -1。 */
int Inertia_Sched_Eval_Arm_Diag(const float q[INERTIA_SCHED_NQ],
                                float m_diag[INERTIA_SCHED_NQ]);

int Inertia_Sched_Init(const Inertia_Sched_Params_TypeDef *params,
                       Inertia_Sched_State_TypeDef *state);
void Inertia_Sched_Reset(Inertia_Sched_State_TypeDef *state);

/* 按当前连杆惯量与周期更新调度状态；输入非法时返回 -1 并置 valid=0，
 * 若已完成过初始化则保留上次有效滤波状态与增益。 */
int Inertia_Sched_Update(const Inertia_Sched_Params_TypeDef *params,
                         Inertia_Sched_State_TypeDef *state, float j_link,
                         float dt_s);

/* 仅更新 speed_pid->Kp/Ki/Kd，不改 Kf 与已有积分状态 I_Output（无扰切换）。 */
int Inertia_Sched_Apply_PID(const Inertia_Sched_State_TypeDef *state,
                            PID_Struct_TypeDef *speed_pid);

/* 组合更新调度参数、应用增益并执行单步带可选抗饱和的速度环计算。 */
float Inertia_Sched_Step_PID(const Inertia_Sched_Params_TypeDef *params,
                             Inertia_Sched_State_TypeDef *state,
                             PID_Struct_TypeDef *speed_pid, float j_link,
                             float dt_s, float target_rad_s,
                             float feedback_rad_s, uint8_t anti_windup);

/*===| 混合 MIT 惯量调度（内置传动比 r = model_per_encoder 与外环 Ki 同步缩放）|===
 *   J_eff(q) = J_Armature + Model_Ratio^2 * M_jj(q)
 *   alpha    = clamp(LPF(J_eff) / J_Ref, Alpha_Min, Alpha_Max)
 *   J_sched  = alpha * J_Ref
 *   kp_mit   = min(J_sched * Wn_RadS^2, Kp_Mit_Max)          (Kp_Mit_Max <= 500)
 *   kd_req   = 2 * Zeta * J_sched * Wn_RadS
 *   kd_mit   = min(kd_req, Kd_Mit_Max)                       (Kd_Mit_Max <= 5)
 *   kd_mcu   = max(0, kd_req - kd_mit)
 *   ki_outer = alpha * Ki_Outer_Base                         (保持 ω_i 恒定) */
#define INERTIA_SCHED_MIT_KP_PROTO_MAX 500.0f
#define INERTIA_SCHED_MIT_KD_PROTO_MAX 5.0f

typedef struct {
  float J_Armature;    /* 电机转子 + 减速器折算惯量 [kg·m²], >= 0 */
  float Model_Ratio;   /* model_per_encoder r (Pitch1=0.5, 其余=1.0), > 0 */
  float J_Ref;         /* 参考总有效惯量 [kg·m²], > 0 */
  float Alpha_Min;     /* 调度因子下限, > 0 且 <= Alpha_Max */
  float Alpha_Max;     /* 调度因子上限, >= Alpha_Min */
  float Wn_RadS;       /* 目标自然角频率 ω_n [rad/s], >= 0 */
  float Zeta;          /* 目标阻尼比 ζ [-], >= 0 */
  float Kp_Mit_Max;    /* 达妙 MIT Kp 上限 [N·m/rad], [0, 500.0f] */
  float Kd_Mit_Max;    /* 达妙 MIT Kd 上限 [N·m·s/rad], [0, 5.0f] */
  float Ki_Outer_Base; /* 对应 J_Ref 的外环慢积分基准增益 [N·m/(rad·s)], >= 0 */
  float Filter_Tau_S;  /* 有效惯量一阶低通时间常数 [s], >= 0 (0=不滤波) */
} Inertia_Sched_MIT_Params_TypeDef;

typedef struct {
  float j_link;        /* URDF 连杆惯量 M_jj(q) [kg·m²] */
  float j_eff;         /* J_Armature + Model_Ratio^2 * j_link [kg·m²] */
  float j_filtered;    /* LPF 后有效惯量 [kg·m²] */
  float j_sched;       /* alpha * J_Ref [kg·m²] */
  float alpha_raw;     /* j_filtered / J_Ref */
  float alpha;         /* clamp(alpha_raw, Alpha_Min, Alpha_Max) */
  float kp_req;        /* j_sched * Wn_RadS^2 */
  float kp_mit;        /* min(kp_req, Kp_Mit_Max) */
  float kd_req;        /* 2 * Zeta * j_sched * Wn_RadS */
  float kd_mit;        /* min(kd_req, Kd_Mit_Max) */
  float kd_mcu;        /* max(0, kd_req - kd_mit) */
  float ki_outer;      /* alpha * Ki_Outer_Base */
  uint8_t kp_clamped;  /* 1 = kp_req 触及 Kp_Mit_Max 协议天花板 */
  uint8_t initialized; /* 1 = 已完成首次有效初始化 */
  uint8_t valid;       /* 1 = 最近一次更新有效 */
} Inertia_Sched_MIT_State_TypeDef;

uint8_t Inertia_Sched_MIT_Params_Valid(
    const Inertia_Sched_MIT_Params_TypeDef *params);
int Inertia_Sched_MIT_Init(const Inertia_Sched_MIT_Params_TypeDef *params,
                           Inertia_Sched_MIT_State_TypeDef *state);
void Inertia_Sched_MIT_Reset(Inertia_Sched_MIT_State_TypeDef *state);
int Inertia_Sched_MIT_Update(const Inertia_Sched_MIT_Params_TypeDef *params,
                             Inertia_Sched_MIT_State_TypeDef *state,
                             float j_link, float dt_s);
int Inertia_Sched_MIT_Apply_SmoothI(
    const Inertia_Sched_MIT_State_TypeDef *state,
    PID_SmoothI_TypeDef *integral);

#endif /* INERTIA_SCHEDULING_H */

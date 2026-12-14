#ifndef TRAJECTORY_OCCURS_H
#define TRAJECTORY_OCCURS_H

#include "FIR.h"
#include <stdint.h>

/* 单关节在线轨迹；全部使用 SI，无电机/PID/RTOS 依赖。 */
typedef struct {
  float q_min; /* rad */
  float q_max; /* rad */
  float v_max; /* rad/s，必须 >0，待实测后由调用者配置 */
  float a_max; /* rad/s²，必须 >0，待实测后由调用者配置 */
} Trajectory_Limits_TypeDef;

typedef struct {
  Trajectory_Limits_TypeDef limits;
  float q_ref;    /* rad */
  float v_ref;    /* rad/s */
  float a_ref;    /* rad/s²：采样时刻的解析加速度，切换点可阶跃 */
  float target;   /* rad：截入软限位后的目标 */
  uint8_t initialized;
  uint8_t settled; /* 参考轨迹到点且零速；不表示实际电机已经到位 */
} Trajectory_StructTypeDef;

typedef enum {
  TRAJECTORY_INVALID = -1,    /* 参数/状态非有限或上限非法；Step/Reset 不修改状态 */
  TRAJECTORY_INFEASIBLE = -2, /* 当前状态已超限或无法在软限位内刹停 */
  TRAJECTORY_MOVING = 0,
  TRAJECTORY_SETTLED = 1,
} Trajectory_Result_EnumTypeDef;

/* 初始化为 q_initial、零速度/加速度；不提供未经实测的默认速度/加速度上限。
 * Init 失败时 initialized=0；成功返回 TRAJECTORY_SETTLED。 */
Trajectory_Result_EnumTypeDef Trajectory_Init(
    Trajectory_StructTypeDef *t, const Trajectory_Limits_TypeDef *limits,
    float q_initial);

/* 模式切换时重置参考状态。v_initial 可传 0；运动中接管可传有效实测速度。
 * 当前速度的刹停位置也必须位于软限位内。成功返回 MOVING 或 SETTLED。 */
Trajectory_Result_EnumTypeDef Trajectory_Reset(
    Trajectory_StructTypeDef *t, float q_initial, float v_initial);

/* 根据 q_target-q_ref 及当前 v_ref 每拍重算加速/巡航/刹车曲线，采样 dt 秒后
 * 的 q_ref/v_ref/a_ref。目标先截入 q_min/max；不对目标差分、不依赖实际反馈。
 * 一拍跨越切换点时按解析分段求值，避免“限制 v_des 后再限 a”造成的离散越界。
 * 目标突变且刹车距离不足时，允许越过新目标再返回，仍遵守软限位；不能瞬停。
 * 速度和加速度受限，未限制 jerk。a_ref 是端点瞬时值，跨切换点时不等于
 * (v_new-v_old)/dt；不要单独滤波这三个参考量。
 * 通过 joint_init_trajectory() 接入 joint_calc() 后，q_ref 进入位置环，
 * v_ref 作为速度前馈进入速度环；未初始化的 joint_t 不会调用本模块。 */
Trajectory_Result_EnumTypeDef Trajectory_Step(
    Trajectory_StructTypeDef *t, float q_target, float dt);

/* 下游同窗 FIR 平滑梯形轨迹（Biagiotti & Melchiorri 级联平滑，不改写 raw 内核）。
 * raw.q_ref / raw.v_ref / raw.a_ref 经 3 个等窗长、非负归一化 FIR 滤波后保持
 * 位置/速度/加速度硬边界并产生有限加加速度（Jerk）；仅当 raw 到位且 FIR 冲刷满
 * taps 拍后置 settled = 1。 */
typedef struct {
  Trajectory_StructTypeDef raw; /* 原始解析梯形轨迹（不被滤波结果覆写） */
  FIR_Struct_TypeDef fir_q;
  FIR_Struct_TypeDef fir_v;
  FIR_Struct_TypeDef fir_a;
  float dt_s;                  /* 固定采样周期 [s]，群延时依赖恒定周期 */
  float q_ref;                 /* 平滑后位置参考 [rad] */
  float v_ref;                 /* 平滑后速度前馈 [rad/s] */
  float a_ref;                 /* 平滑后加速度前馈 [rad/s²] */
  float target;                /* 限幅后的目标 [rad] */
  uint16_t settle_flush_count; /* raw.settled 后已冲刷拍数 */
  uint8_t external_bypass;     /* 1=当前由 SetExternal 直通外部 C² 轨迹 */
  uint8_t initialized;
  uint8_t settled;
} Trajectory_Smoothed_StructTypeDef;

/* 使用自定义非负归一化 weights[0..taps-1] 初始化平滑轨迹；dt_s 须 > 0 且固定。 */
Trajectory_Result_EnumTypeDef Trajectory_Smoothed_Init(
    Trajectory_Smoothed_StructTypeDef *ts,
    const Trajectory_Limits_TypeDef *limits, const float *weights,
    uint16_t taps, float dt_s, float q_initial);

/* 使用等权滑动均值窗口 taps 初始化平滑轨迹（群延时约 (taps - 1) * dt_s / 2）。 */
Trajectory_Result_EnumTypeDef Trajectory_Smoothed_Init_Boxcar(
    Trajectory_Smoothed_StructTypeDef *ts,
    const Trajectory_Limits_TypeDef *limits, uint16_t taps, float dt_s,
    float q_initial);

/* 重置状态并同步将 q/v/a 三个 FIR 窗口分别预填为 q_initial / v_initial / 0。 */
Trajectory_Result_EnumTypeDef Trajectory_Smoothed_Reset(
    Trajectory_Smoothed_StructTypeDef *ts, float q_initial, float v_initial);

/* 严格校验 dt_s 与初始化时 dt_s 一致，推进 raw 并同步喂入 3 个 FIR；
 * 若此前处于 external_bypass 模式，须先调用 Reset 同步 raw 后方可切回内部规划。 */
Trajectory_Result_EnumTypeDef Trajectory_Smoothed_Step(
    Trajectory_Smoothed_StructTypeDef *ts, float q_target, float dt_s);

/* 外部参考旁路直通接口（供上位机 Ruckig C² 轨迹直接注入），跳过内部梯形与 FIR。
 * 会校核 limits 边界与有限性，越界返回 TRAJECTORY_INFEASIBLE。 */
Trajectory_Result_EnumTypeDef Trajectory_Smoothed_SetExternal(
    Trajectory_Smoothed_StructTypeDef *ts, float q_ref, float v_ref,
    float a_ref, uint8_t settled);

#endif

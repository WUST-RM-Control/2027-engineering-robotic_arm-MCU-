#include "joint_calc.h"
#include "DWT.h"
#include <math.h>
#include <string.h>

void PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target,
                            float Feedback) {
  float dt = DWT_GetDeltaT(&PID_Struct->DWT_Count);
  PID_Position_Calculate_Dt(PID_Struct, Target, Feedback, dt);
}

void PID_Incress_Calculate(PID_Struct_TypeDef *PID_Struct, float Target,
                           float Feedback) {
  float dt = DWT_GetDeltaT(&PID_Struct->DWT_Count);
  PID_Incress_Calculate_Dt(PID_Struct, Target, Feedback, dt);
}

static void joint_latch_feedback_fields(const motor_device_t *dev,
                                        const float *position_fb,
                                        joint_feedback_t *fb,
                                        int32_t *round_out) {
  /* CAN ISR 可能在两次成员读取间更新反馈，先关中断原子锁存再计算。 */
  const motor_data_t *data = &dev->data;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  fb->control_cycle = DWT->CYCCNT;
  fb->position = position_fb != NULL ? *position_fb : data->Total_Angle_Rad;
  fb->velocity = data->Velocity_RadS;
  fb->torque = data->Torque;
  fb->raw_position = data->Raw_Total_Angle_Rad;
  fb->estimated_velocity = data->Estimated_Velocity_RadS;
  fb->zero_offset = data->Zero_Offset_Rad;
  fb->feedback_cycle = dev->feedback_cycle;
  fb->feedback_count = dev->feedback_count;
  fb->online = data->If_Online;
  fb->error = data->Error;
  fb->temperature = data->Temperature;
  fb->initialized = data->Position_Initialized;
  fb->enabled = dev->enabled;
  if (round_out != NULL)
    *round_out = data->Round;
  if (primask == 0U)
    __enable_irq();
}

void joint_init_position(joint_t *j, float kp, float ki, float kd, float kf,
                         float i_max, float out_max) {
  PID_Init(&j->position_pid, kp, ki, kd, kf, i_max, out_max);
}

void joint_init_speed(joint_t *j, float kp, float ki, float kd, float kf,
                      float i_max, float out_max) {
  PID_Init(&j->speed_pid, kp, ki, kd, kf, i_max, out_max);
}

static void joint_sync_trajectory_bounds(joint_t *j) {
  if (j == NULL || j->limit_enabled == 0U)
    return;
  j->trajectory.limits.q_min =
      j->fault_limit_enabled != 0U ? j->q_fault_min : j->q_min;
  j->trajectory.limits.q_max =
      j->fault_limit_enabled != 0U ? j->q_fault_max : j->q_max;
}

int joint_init_limits(joint_t *j, float q_min, float q_max) {
  if (j == NULL || !isfinite(q_min) || !isfinite(q_max) || !(q_min < q_max) ||
      !isfinite(q_max - q_min))
    return -1;
  if (j->fault_limit_enabled != 0U &&
      (j->q_fault_min > q_min || j->q_fault_max < q_max))
    return -1;

  j->q_min = q_min;
  j->q_max = q_max;
  j->limit_enabled = 1U;
  if (j->trajectory_enabled != 0U) {
    joint_sync_trajectory_bounds(j);
    j->trajectory_synced = 0U;
  }
  return 0;
}

int joint_init_fault_limits(joint_t *j, float q_fault_min, float q_fault_max) {
  if (j == NULL || !isfinite(q_fault_min) || !isfinite(q_fault_max) ||
      !(q_fault_min < q_fault_max) || !isfinite(q_fault_max - q_fault_min))
    return -1;
  if (j->limit_enabled != 0U &&
      (q_fault_min > j->q_min || q_fault_max < j->q_max))
    return -1;

  j->q_fault_min = q_fault_min;
  j->q_fault_max = q_fault_max;
  j->fault_limit_enabled = 1U;
  if (j->trajectory_enabled != 0U) {
    joint_sync_trajectory_bounds(j);
    j->trajectory_synced = 0U;
  }
  return 0;
}

float joint_teach_friction_comp(const joint_friction_params_t *params,
                                float v_meas, float scale, float v_smooth) {
  if (!Stribeck_Params_Valid(params) || !isfinite(v_meas) || !isfinite(scale) ||
      scale < 0.0f || scale > 1.0f || !isfinite(v_smooth) ||
      !(v_smooth > 0.0f)) {
    return 0.0f;
  }
  float tau = scale * params->Fc_Nm * tanhf(v_meas / v_smooth);
  if (!isfinite(tau))
    return 0.0f;
  if (params->Max_Nm > 0.0f)
    tau = fmaxf(-params->Max_Nm, fminf(params->Max_Nm, tau));
  return tau;
}

int joint_init_friction(joint_t *j, const joint_friction_params_t *params) {
  if (j == NULL)
    return -1;
  j->friction_enabled = 0U;
  j->friction_output = 0.0f;
  if (j->dev == NULL || j->dev->output_is_torque_nm == 0U ||
      !Stribeck_Params_Valid(params))
    return -1;
  j->friction = *params;
  j->friction_enabled = 1U;
  return 0;
}

float joint_friction_feedforward(const joint_t *j, float velocity_ref_rad_s) {
  if (j == NULL || j->friction_enabled == 0U)
    return 0.0f;
  return Stribeck_Calculate(&j->friction, velocity_ref_rad_s);
}

int joint_init_inertia_scheduling(joint_t *j,
                                  const Inertia_Sched_Params_TypeDef *params) {
  if (j == NULL)
    return -1;
  j->inertia_sched_enabled = 0U;
  if (Inertia_Sched_Init(params, &j->inertia_state) != 0)
    return -1;
  j->inertia_sched = *params;
  j->inertia_sched_enabled = 1U;
  PID_Set_AntiWindup(&j->speed_pid, 1U);
  return 0;
}

void joint_disable_inertia_scheduling(joint_t *j) {
  if (j == NULL)
    return;
  j->inertia_sched_enabled = 0U;
  Inertia_Sched_Reset(&j->inertia_state);
}

int joint_update_inertia_scheduling(joint_t *j, float j_link_kg_m2,
                                    float dt_s) {
  if (j == NULL || j->inertia_sched_enabled == 0U)
    return -1;
  if (Inertia_Sched_Update(&j->inertia_sched, &j->inertia_state, j_link_kg_m2,
                           dt_s) != 0)
    return -1;
  return Inertia_Sched_Apply_PID(&j->inertia_state, &j->speed_pid);
}

int joint_init_trajectory(joint_t *j, float v_max, float a_max, float dt_s) {
  if (j == NULL)
    return -1;

  j->trajectory_enabled = 0U;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  j->trajectory_dt_s = 0.0f;
  j->trajectory_position_ref = 0.0f;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;

  if (j->limit_enabled == 0U || !isfinite(j->q_min) || !isfinite(j->q_max) ||
      !(j->q_min < j->q_max) || !isfinite(j->q_max - j->q_min) ||
      !isfinite(v_max) || !(v_max > 0.0f) || !isfinite(a_max) ||
      !(a_max > 0.0f) || !isfinite(dt_s) || !(dt_s > 0.0f))
    return -1;

  j->trajectory = (Trajectory_StructTypeDef){0};
  joint_sync_trajectory_bounds(j);
  j->trajectory.limits.v_max = v_max;
  j->trajectory.limits.a_max = a_max;
  j->trajectory_dt_s = dt_s;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  j->trajectory_enabled = 1U;
  return 0;
}

void joint_disable_trajectory(joint_t *j) {
  if (j == NULL)
    return;
  j->trajectory_enabled = 0U;
  j->trajectory_synced = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
}

int joint_set_external_ref(joint_t *j, uint8_t enabled) {
  if (j == NULL)
    return -1;
  uint8_t next = enabled != 0U ? 1U : 0U;
  if (next != 0U && j->external_ref_enabled == 0U) {
    /* 首次切入外部参考时先对齐到当前限幅实测角度（未初始化则取当前目标），防跳变 */
    float seed = j->q_target;
    if (j->feedback.initialized != 0U && isfinite(j->feedback.position))
      seed = j->feedback.position;
    if (!isfinite(seed))
      seed = 0.0f;
    if (j->limit_enabled != 0U && isfinite(j->q_min) && isfinite(j->q_max) &&
        j->q_min < j->q_max) {
      seed = fmaxf(j->q_min, fminf(j->q_max, seed));
    }
    j->external_q_ref = seed;
    j->external_v_ref = 0.0f;
    j->external_a_ref = 0.0f;
  } else if (j->external_ref_enabled != 0U && next == 0U) {
    j->trajectory_synced = 0U;
    j->trajectory.initialized = 0U;
    j->trajectory_state =
        j->trajectory_enabled != 0U ? JOINT_TRAJ_WAIT_INIT : JOINT_TRAJ_OFF;
    j->trajectory_velocity_ff = 0.0f;
    j->trajectory_acceleration_ref = 0.0f;
  }
  j->external_ref_enabled = next;
  return 0;
}

int joint_set_external_target(joint_t *j, float q_ref, float v_ref,
                              float a_ref) {
  if (j == NULL || !isfinite(q_ref) || !isfinite(v_ref) || !isfinite(a_ref))
    return -1;
  if (j->limit_enabled != 0U) {
    if (!isfinite(j->q_min) || !isfinite(j->q_max) || !(j->q_min < j->q_max) ||
        q_ref < j->q_min || q_ref > j->q_max) {
      return -1;
    }
  }
  j->external_q_ref = q_ref;
  j->external_v_ref = v_ref;
  j->external_a_ref = a_ref;
  j->q_target = q_ref;
  return 0;
}

static void joint_refresh_timebase(joint_t *j) {
  (void)DWT_GetDeltaT(&j->position_pid.DWT_Count);
  (void)DWT_GetDeltaT(&j->speed_pid.DWT_Count);
}

static int joint_update_trajectory(joint_t *j, float target, float position,
                                   uint8_t enabled) {
  if (j == NULL || j->trajectory_enabled == 0U)
    return 0;

  if (j->feedback.initialized == 0U) {
    j->trajectory_synced = 0U;
    j->trajectory.initialized = 0U;
    j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
    j->trajectory_position_ref = 0.0f;
    return -1;
  }

  joint_sync_trajectory_bounds(j);
  if (position < j->trajectory.limits.q_min ||
      position > j->trajectory.limits.q_max) {
    j->trajectory_synced = 0U;
    j->trajectory.initialized = 0U;
    j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  Trajectory_Result_EnumTypeDef result;
  if (j->trajectory_synced == 0U) {
    result = Trajectory_Init(&j->trajectory, &j->trajectory.limits, position);
    if (result < 0) {
      j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
      return -1;
    }
    j->trajectory_synced = 1U;
    if (enabled != 0U)
      result = Trajectory_Step(&j->trajectory, target, j->trajectory_dt_s);
  } else if (enabled == 0U) {
    /* 失能期间不让参考轨迹在后台走；重新使能时从当前反馈平滑起步。 */
    result = Trajectory_Reset(&j->trajectory, position, 0.0f);
  } else {
    result = Trajectory_Step(&j->trajectory, target, j->trajectory_dt_s);
  }
  if (result < 0) {
    j->trajectory_synced = 0U;
    j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  j->trajectory_position_ref = j->trajectory.q_ref;
  j->trajectory_velocity_ff = j->trajectory.v_ref;
  j->trajectory_acceleration_ref = j->trajectory.a_ref;
  j->trajectory_state = JOINT_TRAJ_READY;
  return 0;
}

void joint_reset(joint_t *j) {
  if (j == NULL)
    return;
  j->position_pid.I_Output = 0.0f;
  j->position_pid.Error_Last = 0.0f;
  j->speed_pid.I_Output = 0.0f;
  j->speed_pid.Error_Last = 0.0f;
  j->friction_output = 0.0f;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
  j->output = 0.0f;
}

void joint_reset_trajectory(joint_t *j) {
  if (j == NULL)
    return;
  j->trajectory_synced = 0U;
  j->trajectory.initialized = 0U;
  j->trajectory_velocity_ff = 0.0f;
  j->trajectory_acceleration_ref = 0.0f;
  j->trajectory_state =
      j->trajectory_enabled != 0U ? JOINT_TRAJ_WAIT_INIT : JOINT_TRAJ_OFF;
}

float joint_calc_speed(joint_t *j, float speed_ref_rad_s,
                       float speed_feedback_rad_s, uint8_t control_enabled) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  if (!isfinite(speed_ref_rad_s) || !isfinite(speed_feedback_rad_s)) {
    joint_reset(j);
    joint_refresh_timebase(j);
    return 0.0f;
  }
  if (j->inertia_sched_enabled != 0U) {
    PID_Set_AntiWindup(&j->speed_pid, 1U);
    if (j->inertia_state.valid != 0U)
      (void)Inertia_Sched_Apply_PID(&j->inertia_state, &j->speed_pid);
  }
  float prev_i = j->speed_pid.I_Output;
  /* 失能时继续刷新时基，恢复后不会把整段停机时间积分进去。 */
  PID_Position_Calculate(&j->speed_pid, speed_ref_rad_s, speed_feedback_rad_s);
  if (j->dev->enabled == 0U || control_enabled == 0U) {
    joint_reset(j);
    return 0.0f;
  }
  j->friction_output = joint_friction_feedforward(j, j->speed_pid.Target);
  float limit = fabsf(j->speed_pid.Output_Max);
  float total_raw = j->speed_pid.Output + j->friction_output;
  if (j->speed_pid.Anti_Windup != 0U && isfinite(limit)) {
    float delta_i = j->speed_pid.I_Output - prev_i;
    if ((total_raw > limit && delta_i > 0.0f) ||
        (total_raw < -limit && delta_i < 0.0f)) {
      j->speed_pid.I_Output = prev_i;
      float recomputed = j->speed_pid.K_Output + prev_i +
                         j->speed_pid.D_Output + j->speed_pid.F_Output;
      j->speed_pid.Output = fmaxf(-limit, fminf(limit, recomputed));
      total_raw = j->speed_pid.Output + j->friction_output;
    }
  }
  j->output = fmaxf(-limit, fminf(limit, total_raw));
  return j->output;
}

static void joint_latch_feedback(joint_t *j) {
  joint_latch_feedback_fields(j->dev, j->position_fb, &j->feedback, NULL);
}

static float joint_unilateral_soft_wall(float pos, float vel, float q_min,
                                        float q_max, float stiffness,
                                        float damping) {
  if (!isfinite(pos) || !isfinite(vel) || !isfinite(q_min) ||
      !isfinite(q_max) || !(q_min < q_max))
    return 0.0f;
  const float k = (isfinite(stiffness) && stiffness > 0.0f) ? stiffness : 0.0f;
  const float d = (isfinite(damping) && damping > 0.0f) ? damping : 0.0f;
  if (pos < q_min) {
    /* 双向阻尼消耗回弹动能，同时限幅为非负，绝不在越限外拉拽 */
    const float tau_w = k * (q_min - pos) - d * vel;
    return (tau_w > 0.0f) ? tau_w : 0.0f;
  }
  if (pos > q_max) {
    const float tau_w = -k * (pos - q_max) - d * vel;
    return (tau_w < 0.0f) ? tau_w : 0.0f;
  }
  return 0.0f;
}

/* 通用重力漂浮实现：由调用者指定软限位墙窗口，共用原子锁存与安全保护路径。 */
static float joint_calc_gravity_float_impl(joint_t *j, float viscous_damping,
                                           uint8_t use_wall, float q_wall_min,
                                           float q_wall_max,
                                           float limit_stiffness,
                                           float limit_damping) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  j->control_valid = 0U;
  joint_latch_feedback(j);

  j->trajectory_synced = 0U;
  j->trajectory.initialized = 0U;
  j->trajectory_state = JOINT_TRAJ_OFF;
  joint_reset(j);
  joint_refresh_timebase(j);

  const joint_feedback_t *fb = &j->feedback;
  if (fb->initialized == 0U || !isfinite(fb->position) ||
      !isfinite(fb->velocity))
    return 0.0f;

  j->trajectory_position_ref = fb->position;
  float tau = 0.0f;
  if (fb->enabled != 0U) {
    if (isfinite(viscous_damping) && viscous_damping > 0.0f)
      tau -= viscous_damping * fb->velocity;

    if (use_wall != 0U) {
      tau += joint_unilateral_soft_wall(fb->position, fb->velocity, q_wall_min,
                                        q_wall_max, limit_stiffness,
                                        limit_damping);
    }

    float limit = fabsf(j->speed_pid.Output_Max);
    if (isfinite(limit))
      tau = fmaxf(-limit, fminf(limit, tau));
    else
      tau = 0.0f;
  }

  j->output = isfinite(tau) ? tau : 0.0f;
  j->control_valid = 1U;
  return j->output;
}

float joint_calc_gravity_float(joint_t *j, float viscous_damping,
                               float limit_stiffness, float limit_damping) {
  if (j == NULL)
    return 0.0f;
  return joint_calc_gravity_float_impl(j, viscous_damping, j->limit_enabled,
                                       j->q_min, j->q_max, limit_stiffness,
                                       limit_damping);
}

float joint_calc_gravity_float_window(joint_t *j, float viscous_damping,
                                      float q_wall_min, float q_wall_max,
                                      float limit_stiffness,
                                      float limit_damping) {
  return joint_calc_gravity_float_impl(j, viscous_damping, 1U, q_wall_min,
                                       q_wall_max, limit_stiffness,
                                       limit_damping);
}

float joint_calc(joint_t *j) {
  if (j == NULL || j->dev == NULL)
    return 0.0f;
  j->control_valid = 0U;
  joint_latch_feedback(j);
  const joint_feedback_t *fb = &j->feedback;

  if (!isfinite(j->q_target)) {
    joint_reset(j);
    joint_refresh_timebase(j);
    return 0.0f;
  }
  float target = j->q_target;
  if (j->limit_enabled != 0U) {
    if (!isfinite(j->q_min) || !isfinite(j->q_max) || !(j->q_min < j->q_max)) {
      joint_reset(j);
      joint_refresh_timebase(j);
      return 0.0f;
    }
    target = fmaxf(j->q_min, fminf(j->q_max, target));
    j->q_target = target;
  }

  float speed_set = target;
  if (j->mode == JOINT_MODE_CASCADE) {
    float position = fb->position;
    if (fb->initialized == 0U || !isfinite(position)) {
      if (j->trajectory_enabled != 0U || j->external_ref_enabled != 0U) {
        j->trajectory_synced = 0U;
        j->trajectory.initialized = 0U;
        j->trajectory_state = JOINT_TRAJ_WAIT_INIT;
        j->trajectory_position_ref = 0.0f;
      }
      joint_reset(j);
      joint_refresh_timebase(j);
      return 0.0f;
    }

    uint8_t use_ref_ff = 0U;
    if (j->external_ref_enabled != 0U) {
      if ((j->fault_limit_enabled != 0U &&
           (!isfinite(j->q_fault_min) || !isfinite(j->q_fault_max) ||
            !(j->q_fault_min < j->q_fault_max) || position < j->q_fault_min ||
            position > j->q_fault_max)) ||
          !isfinite(j->external_q_ref) || !isfinite(j->external_v_ref) ||
          !isfinite(j->external_a_ref) ||
          (j->limit_enabled != 0U &&
           (j->external_q_ref < j->q_min || j->external_q_ref > j->q_max))) {
        j->trajectory_synced = 0U;
        j->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
        joint_reset(j);
        joint_refresh_timebase(j);
        return 0.0f;
      }
      j->trajectory_synced = 0U;
      j->trajectory_position_ref = j->external_q_ref;
      j->trajectory_velocity_ff = j->external_v_ref;
      j->trajectory_acceleration_ref = j->external_a_ref;
      j->trajectory_state = JOINT_TRAJ_READY;
      use_ref_ff = 1U;
    } else if (j->trajectory_enabled != 0U) {
      if (joint_update_trajectory(j, target, position, fb->enabled) != 0) {
        joint_reset(j);
        joint_refresh_timebase(j);
        return 0.0f;
      }
      use_ref_ff = 1U;
    }

    if (use_ref_ff != 0U) {
      /* 轨迹 q_ref 进位置环，解析 v_ref 作为速度环的同单位前馈。 */
      PID_Position_Calculate(&j->position_pid, j->trajectory_position_ref,
                             position);
      speed_set = j->position_pid.Output + j->trajectory_velocity_ff;

      /* 轨迹速度和位置反馈共同构成速度目标，仍受位置环速度上限约束。 */
      float speed_limit = fabsf(j->position_pid.Output_Max);
      if (isfinite(speed_limit) && speed_limit >= 0.0f)
        speed_set = fmaxf(-speed_limit, fminf(speed_limit, speed_set));
    } else {
      j->trajectory_state = JOINT_TRAJ_OFF;
      j->trajectory_position_ref = target;
      j->trajectory_velocity_ff = 0.0f;
      j->trajectory_acceleration_ref = 0.0f;
      PID_Position_Calculate(&j->position_pid, target, position);
      speed_set = j->position_pid.Output;
    }
  }
  float result = joint_calc_speed(j, speed_set, fb->velocity, fb->enabled);
  j->control_valid = isfinite(speed_set) && isfinite(fb->velocity);
  return result;
}

/*===|==================== 混合 MIT 控制中间层 ====================|===*/

static void joint_mit_sync_trajectory_bounds(joint_mit_t *jm) {
  if (jm == NULL || jm->limit_enabled == 0U)
    return;
  jm->trajectory.raw.limits.q_min =
      jm->fault_limit_enabled != 0U ? jm->q_fault_min : jm->q_min;
  jm->trajectory.raw.limits.q_max =
      jm->fault_limit_enabled != 0U ? jm->q_fault_max : jm->q_max;
}

static void joint_mit_clear_cmd(joint_mit_t *jm, float p_des) {
  jm->cmd = (joint_mit_cmd_t){.p_des = isfinite(p_des) ? p_des : 0.0f};
  jm->output = 0.0f;
}

static float joint_mit_clamp_sym(float v, float limit) {
  if (!isfinite(v) || !isfinite(limit) || limit <= 0.0f)
    return 0.0f;
  return fmaxf(-limit, fminf(limit, v));
}

static float joint_mit_filter_vel_err(joint_mit_t *jm, float v_err,
                                      float dt_s) {
  if (!isfinite(jm->damp_lpf_tau_s) || jm->damp_lpf_tau_s <= 0.0f) {
    jm->damp_vel_err_filt = v_err;
    jm->damp_lpf_initialized = 1U;
    return v_err;
  }
  if (jm->damp_lpf_initialized == 0U || !isfinite(jm->damp_vel_err_filt)) {
    jm->damp_vel_err_filt = v_err;
    jm->damp_lpf_initialized = 1U;
    return v_err;
  }
  float k = dt_s / (jm->damp_lpf_tau_s + dt_s);
  jm->damp_vel_err_filt += k * (v_err - jm->damp_vel_err_filt);
  return jm->damp_vel_err_filt;
}

static float joint_mit_soft_wall(const joint_mit_t *jm, float pos, float vel) {
  if (jm == NULL)
    return 0.0f;
  if (jm->soft_wall_bounds_set != 0U) {
    return joint_unilateral_soft_wall(pos, vel, jm->soft_wall_q_min,
                                      jm->soft_wall_q_max,
                                      jm->soft_wall_stiffness,
                                      jm->soft_wall_damping);
  }
  if (jm->limit_enabled == 0U)
    return 0.0f;
  return joint_unilateral_soft_wall(pos, vel, jm->q_min, jm->q_max,
                                    jm->soft_wall_stiffness,
                                    jm->soft_wall_damping);
}

int joint_init_MIT(joint_mit_t *jm, motor_device_t *dev, float kp_mit,
                   float kd_mit, float kd_mcu, float tau_damp_max,
                   float tau_total_max) {
  if (jm == NULL)
    return -1;
  jm->gains_configured = 0U;
  jm->control_valid = 0U;
  joint_mit_clear_cmd(jm, 0.0f);

  if (dev == NULL || !isfinite(kp_mit) || !isfinite(kd_mit) ||
      !isfinite(kd_mcu) || !isfinite(tau_damp_max) ||
      !isfinite(tau_total_max) || kp_mit < 0.0f ||
      kp_mit > INERTIA_SCHED_MIT_KP_PROTO_MAX || kd_mit < 0.0f ||
      kd_mit > INERTIA_SCHED_MIT_KD_PROTO_MAX || kd_mcu < 0.0f ||
      tau_damp_max < 0.0f || !(tau_total_max > 0.0f)) {
    jm->base_kp_mit = 0.0f;
    jm->base_kd_mit = 0.0f;
    jm->base_kd_mcu = 0.0f;
    jm->tau_damp_max = 0.0f;
    jm->tau_total_max = 0.0f;
    return -1;
  }

  jm->dev = dev;
  jm->base_kp_mit = kp_mit;
  jm->base_kd_mit = kd_mit;
  jm->base_kd_mcu = kd_mcu;
  jm->tau_damp_max = tau_damp_max;
  jm->tau_total_max = tau_total_max;
  if (jm->impedance_scale_set == 0U) {
    jm->kp_scale = 1.0f;
    jm->kd_scale = 1.0f;
  }
  jm->gains_configured = 1U;
  return 0;
}

int joint_mit_init_limits(joint_mit_t *jm, float q_min, float q_max) {
  if (jm == NULL || !isfinite(q_min) || !isfinite(q_max) || !(q_min < q_max) ||
      !isfinite(q_max - q_min))
    return -1;
  if (jm->fault_limit_enabled != 0U &&
      (jm->q_fault_min > q_min || jm->q_fault_max < q_max))
    return -1;

  jm->q_min = q_min;
  jm->q_max = q_max;
  jm->limit_enabled = 1U;
  if (jm->trajectory_enabled != 0U) {
    joint_mit_sync_trajectory_bounds(jm);
    jm->trajectory_synced = 0U;
    jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  }
  return 0;
}

int joint_mit_init_fault_limits(joint_mit_t *jm, float q_fault_min,
                                float q_fault_max) {
  if (jm == NULL || !isfinite(q_fault_min) || !isfinite(q_fault_max) ||
      !(q_fault_min < q_fault_max) || !isfinite(q_fault_max - q_fault_min))
    return -1;
  if (jm->limit_enabled != 0U &&
      (q_fault_min > jm->q_min || q_fault_max < jm->q_max))
    return -1;

  jm->q_fault_min = q_fault_min;
  jm->q_fault_max = q_fault_max;
  jm->fault_limit_enabled = 1U;
  if (jm->trajectory_enabled != 0U) {
    joint_mit_sync_trajectory_bounds(jm);
    jm->trajectory_synced = 0U;
    jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  }
  return 0;
}

int joint_mit_init_trajectory_weights(joint_mit_t *jm, float v_max, float a_max,
                                      float dt_s, const float *weights,
                                      uint16_t fir_taps) {
  if (jm == NULL)
    return -1;

  jm->trajectory_enabled = 0U;
  jm->trajectory_synced = 0U;
  jm->trajectory_state = JOINT_TRAJ_OFF;
  jm->trajectory_dt_s = 0.0f;
  jm->trajectory_position_ref = 0.0f;
  jm->trajectory_velocity_ff = 0.0f;
  jm->trajectory_acceleration_ref = 0.0f;
  jm->trajectory = (Trajectory_Smoothed_StructTypeDef){0};

  if (jm->limit_enabled == 0U || !isfinite(jm->q_min) || !isfinite(jm->q_max) ||
      !(jm->q_min < jm->q_max) || !isfinite(jm->q_max - jm->q_min) ||
      !isfinite(v_max) || !(v_max > 0.0f) || !isfinite(a_max) ||
      !(a_max > 0.0f) || !isfinite(dt_s) || !(dt_s > 0.0f))
    return -1;

  float bmin = jm->fault_limit_enabled != 0U ? jm->q_fault_min : jm->q_min;
  float bmax = jm->fault_limit_enabled != 0U ? jm->q_fault_max : jm->q_max;
  float q_mid = 0.5f * (bmin + bmax);
  Trajectory_Limits_TypeDef limits = {
      .q_min = bmin, .q_max = bmax, .v_max = v_max, .a_max = a_max};

  Trajectory_Result_EnumTypeDef rc =
      (weights == NULL)
          ? Trajectory_Smoothed_Init_Boxcar(&jm->trajectory, &limits, fir_taps,
                                            dt_s, q_mid)
          : Trajectory_Smoothed_Init(&jm->trajectory, &limits, weights,
                                     fir_taps, dt_s, q_mid);
  if (rc < 0) {
    jm->trajectory = (Trajectory_Smoothed_StructTypeDef){0};
    return -1;
  }

  jm->trajectory_dt_s = dt_s;
  jm->trajectory_synced = 0U;
  jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  jm->trajectory_enabled = 1U;
  return 0;
}

int joint_mit_init_trajectory(joint_mit_t *jm, float v_max, float a_max,
                              float dt_s, uint16_t fir_taps) {
  return joint_mit_init_trajectory_weights(jm, v_max, a_max, dt_s, NULL,
                                           fir_taps);
}

void joint_mit_disable_trajectory(joint_mit_t *jm) {
  if (jm == NULL)
    return;
  jm->trajectory_enabled = 0U;
  jm->trajectory_synced = 0U;
  jm->trajectory_state = JOINT_TRAJ_OFF;
  jm->trajectory_velocity_ff = 0.0f;
  jm->trajectory_acceleration_ref = 0.0f;
}

int joint_mit_init_friction(joint_mit_t *jm,
                            const joint_friction_params_t *params) {
  if (jm == NULL)
    return -1;
  jm->friction_enabled = 0U;
  jm->cmd.tau_friction = 0.0f;
  if (jm->dev == NULL || jm->dev->output_is_torque_nm == 0U ||
      !Stribeck_Params_Valid(params))
    return -1;
  jm->friction = *params;
  jm->friction_enabled = 1U;
  return 0;
}

int joint_mit_init_inertia_scheduling(
    joint_mit_t *jm, const Inertia_Sched_MIT_Params_TypeDef *params) {
  if (jm == NULL)
    return -1;
  jm->inertia_sched_enabled = 0U;
  if (Inertia_Sched_MIT_Init(params, &jm->inertia_state) != 0)
    return -1;
  jm->inertia_sched = *params;
  jm->inertia_sched_enabled = 1U;
  return 0;
}

void joint_mit_disable_inertia_scheduling(joint_mit_t *jm) {
  if (jm == NULL)
    return;
  jm->inertia_sched_enabled = 0U;
  Inertia_Sched_MIT_Reset(&jm->inertia_state);
}

int joint_mit_update_inertia_scheduling(joint_mit_t *jm, float j_link_kg_m2,
                                        float dt_s) {
  if (jm == NULL || jm->inertia_sched_enabled == 0U)
    return -1;
  if (Inertia_Sched_MIT_Update(&jm->inertia_sched, &jm->inertia_state,
                               j_link_kg_m2, dt_s) != 0)
    return -1;
  return Inertia_Sched_MIT_Apply_SmoothI(&jm->inertia_state, &jm->integral);
}

int joint_mit_init_integral(joint_mit_t *jm, float ki, float e0, float i_max,
                            float tau_bleed_s) {
  if (jm == NULL || !isfinite(tau_bleed_s) || tau_bleed_s < 0.0f)
    return -1;
  if (PID_SmoothI_Init(&jm->integral, ki, e0, i_max) != 0)
    return -1;
  jm->tau_bleed_s = tau_bleed_s;
  return 0;
}

int joint_mit_init_damping_lpf(joint_mit_t *jm, float lpf_tau_s) {
  if (jm == NULL || !isfinite(lpf_tau_s) || lpf_tau_s < 0.0f)
    return -1;
  jm->damp_lpf_tau_s = lpf_tau_s;
  jm->damp_vel_err_filt = 0.0f;
  jm->damp_lpf_initialized = 0U;
  return 0;
}

int joint_mit_set_mode(joint_mit_t *jm, joint_mit_mode_t mode) {
  if (jm == NULL || (mode != JOINT_MIT_MODE_TRACK &&
                     mode != JOINT_MIT_MODE_COMPLIANT &&
                     mode != JOINT_MIT_MODE_GRAVITY_FLOAT))
    return -1;
  if (jm->mode != mode) {
    /* 模式切换时重置轨迹同步与滤波历史，保留积分状态供下拍平滑泄放或衔接 */
    jm->trajectory_synced = 0U;
    if (jm->trajectory_enabled != 0U)
      jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
    jm->damp_lpf_initialized = 0U;
    jm->mode = mode;
  }
  return 0;
}

int joint_mit_set_impedance_scale(joint_mit_t *jm, float kp_scale,
                                  float kd_scale) {
  if (jm == NULL || !isfinite(kp_scale) || !isfinite(kd_scale) ||
      kp_scale < 0.0f || kp_scale > 1.0f || kd_scale < 0.0f || kd_scale > 1.0f)
    return -1;
  jm->kp_scale = kp_scale;
  jm->kd_scale = kd_scale;
  jm->impedance_scale_set = 1U;
  return 0;
}

int joint_mit_set_gravity_float(joint_mit_t *jm, float viscous_damping,
                                float wall_stiffness, float wall_damping) {
  if (jm == NULL || !isfinite(viscous_damping) || !isfinite(wall_stiffness) ||
      !isfinite(wall_damping) || viscous_damping < 0.0f ||
      wall_stiffness < 0.0f || wall_damping < 0.0f)
    return -1;
  jm->float_viscous_damping = viscous_damping;
  jm->soft_wall_stiffness = wall_stiffness;
  jm->soft_wall_damping = wall_damping;
  return 0;
}

int joint_mit_set_soft_wall_bounds(joint_mit_t *jm, float q_min, float q_max) {
  if (jm == NULL || !isfinite(q_min) || !isfinite(q_max) || !(q_min < q_max) ||
      !isfinite(q_max - q_min))
    return -1;
  if (jm->limit_enabled != 0U && (q_min < jm->q_min || q_max > jm->q_max))
    return -1;
  jm->soft_wall_q_min = q_min;
  jm->soft_wall_q_max = q_max;
  jm->soft_wall_bounds_set = 1U;
  return 0;
}

void joint_mit_clear_soft_wall_bounds(joint_mit_t *jm) {
  if (jm == NULL)
    return;
  jm->soft_wall_bounds_set = 0U;
  jm->soft_wall_q_min = 0.0f;
  jm->soft_wall_q_max = 0.0f;
}

int joint_mit_set_external_ref(joint_mit_t *jm, uint8_t enabled) {
  if (jm == NULL)
    return -1;
  uint8_t next = enabled != 0U ? 1U : 0U;
  if (next != 0U && jm->external_ref_enabled == 0U) {
    /* 首次切入外部参考时先对齐到当前限幅实测角度（未初始化则取当前目标），防跳变 */
    float seed = jm->q_target;
    if (jm->feedback.initialized != 0U && isfinite(jm->feedback.position))
      seed = jm->feedback.position;
    if (!isfinite(seed))
      seed = 0.0f;
    if (jm->limit_enabled != 0U && isfinite(jm->q_min) && isfinite(jm->q_max) &&
        jm->q_min < jm->q_max) {
      seed = fmaxf(jm->q_min, fminf(jm->q_max, seed));
    }
    jm->external_q_ref = seed;
    jm->external_v_ref = 0.0f;
    jm->external_a_ref = 0.0f;
  } else if (jm->external_ref_enabled != 0U && next == 0U) {
    /* 从外部直通退回内部规划时，须在下拍用当前实测位置 Reset raw + FIR */
    jm->trajectory_synced = 0U;
    if (jm->trajectory_enabled != 0U)
      jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
  }
  jm->external_ref_enabled = next;
  return 0;
}

int joint_mit_set_external_target(joint_mit_t *jm, float q_ref, float v_ref,
                                  float a_ref) {
  if (jm == NULL || !isfinite(q_ref) || !isfinite(v_ref) || !isfinite(a_ref))
    return -1;
  if (jm->limit_enabled != 0U) {
    if (!isfinite(jm->q_min) || !isfinite(jm->q_max) || !(jm->q_min < jm->q_max) ||
        q_ref < jm->q_min || q_ref > jm->q_max) {
      return -1;
    }
  }
  jm->external_q_ref = q_ref;
  jm->external_v_ref = v_ref;
  jm->external_a_ref = a_ref;
  jm->q_target = q_ref;
  return 0;
}

void joint_mit_reset(joint_mit_t *jm) {
  if (jm == NULL)
    return;
  PID_SmoothI_Reset(&jm->integral);
  jm->damp_vel_err_filt = 0.0f;
  jm->damp_lpf_initialized = 0U;
  jm->trajectory_synced = 0U;
  jm->trajectory_state =
      jm->trajectory_enabled != 0U ? JOINT_TRAJ_WAIT_INIT : JOINT_TRAJ_OFF;
  jm->trajectory_velocity_ff = 0.0f;
  jm->trajectory_acceleration_ref = 0.0f;
  jm->control_valid = 0U;
  joint_mit_clear_cmd(jm, 0.0f);
}

static int joint_mit_update_trajectory(joint_mit_t *jm, float target,
                                       float v_ext, float a_ext, float position,
                                       float dt_s) {
  if (jm->external_ref_enabled != 0U) {
    if (jm->trajectory_enabled != 0U) {
      joint_mit_sync_trajectory_bounds(jm);
      uint8_t settled =
          (fabsf(v_ext) <= 1e-6f && fabsf(a_ext) <= 1e-6f) ? 1U : 0U;
      Trajectory_Result_EnumTypeDef rc = Trajectory_Smoothed_SetExternal(
          &jm->trajectory, target, v_ext, a_ext, settled);
      if (rc < 0) {
        jm->trajectory_synced = 0U;
        jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
        return -1;
      }
      jm->trajectory_position_ref = jm->trajectory.q_ref;
      jm->trajectory_velocity_ff = jm->trajectory.v_ref;
      jm->trajectory_acceleration_ref = jm->trajectory.a_ref;
      jm->trajectory_state = JOINT_TRAJ_READY;
      return 0;
    }
    jm->trajectory_position_ref = target;
    jm->trajectory_velocity_ff = v_ext;
    jm->trajectory_acceleration_ref = a_ext;
    jm->trajectory_state = JOINT_TRAJ_OFF;
    return 0;
  }

  if (jm->trajectory_enabled == 0U) {
    jm->trajectory_position_ref = target;
    jm->trajectory_velocity_ff = 0.0f;
    jm->trajectory_acceleration_ref = 0.0f;
    jm->trajectory_state = JOINT_TRAJ_OFF;
    return 0;
  }

  joint_mit_sync_trajectory_bounds(jm);
  if (position < jm->trajectory.raw.limits.q_min ||
      position > jm->trajectory.raw.limits.q_max) {
    jm->trajectory_synced = 0U;
    jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  Trajectory_Result_EnumTypeDef rc;
  if (jm->trajectory_synced == 0U || jm->trajectory.external_bypass != 0U) {
    rc = Trajectory_Smoothed_Reset(&jm->trajectory, position, 0.0f);
    if (rc < 0) {
      jm->trajectory_synced = 0U;
      jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
      return -1;
    }
    jm->trajectory_synced = 1U;
  }

  rc = Trajectory_Smoothed_Step(&jm->trajectory, target, dt_s);
  if (rc < 0) {
    jm->trajectory_synced = 0U;
    jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    return -1;
  }

  jm->trajectory_position_ref = jm->trajectory.q_ref;
  jm->trajectory_velocity_ff = jm->trajectory.v_ref;
  jm->trajectory_acceleration_ref = jm->trajectory.a_ref;
  jm->trajectory_state = JOINT_TRAJ_READY;
  return 0;
}

float joint_calc_MIT(joint_mit_t *jm, float q_target, float v_target_ext,
                     float tau_ext_ff, float dt_s) {
  return joint_calc_MIT_ext(jm, q_target, v_target_ext, 0.0f, tau_ext_ff, dt_s);
}

float joint_calc_MIT_ext(joint_mit_t *jm, float q_target, float v_target_ext,
                         float a_target_ext, float tau_ext_ff, float dt_s) {
  if (jm == NULL || jm->dev == NULL)
    return 0.0f;

  jm->control_valid = 0U;
  jm->fault_latched = 0U;
  joint_latch_feedback_fields(jm->dev, jm->position_fb, &jm->feedback,
                              &jm->feedback_round);
  const joint_feedback_t *fb = &jm->feedback;

  /* 1. 基础配置与周期/输入有限性校核 */
  if (jm->gains_configured == 0U || !isfinite(jm->tau_total_max) ||
      !(jm->tau_total_max > 0.0f) || !isfinite(dt_s) || !(dt_s > 0.0f) ||
      !isfinite(tau_ext_ff)) {
    jm->fault_latched = 1U;
    PID_SmoothI_Reset(&jm->integral);
    jm->damp_lpf_initialized = 0U;
    joint_mit_clear_cmd(jm, 0.0f);
    return 0.0f;
  }

  if (jm->mode != JOINT_MIT_MODE_GRAVITY_FLOAT &&
      (!isfinite(q_target) || !isfinite(v_target_ext) ||
       !isfinite(a_target_ext))) {
    jm->fault_latched = 1U;
    PID_SmoothI_Reset(&jm->integral);
    jm->damp_lpf_initialized = 0U;
    joint_mit_clear_cmd(jm, 0.0f);
    return 0.0f;
  }

  /* 2. 首帧初始化、有限性、单圈 Round == 0 与硬故障限位安全门检 */
  if (fb->initialized == 0U || !isfinite(fb->position) ||
      !isfinite(fb->velocity) || !isfinite(fb->zero_offset)) {
    jm->fault_latched = 1U;
    jm->trajectory_synced = 0U;
    if (jm->trajectory_enabled != 0U)
      jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
    PID_SmoothI_Reset(&jm->integral);
    jm->damp_lpf_initialized = 0U;
    joint_mit_clear_cmd(jm, 0.0f);
    return 0.0f;
  }

  if (jm->feedback_round != 0) {
    /* 达妙单圈断电重启若错圈（Round != 0），严禁进入 MIT 位置闭环 */
    jm->fault_latched = 1U;
    jm->trajectory_synced = 0U;
    if (jm->trajectory_enabled != 0U)
      jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
    (void)PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
    jm->damp_lpf_initialized = 0U;
    joint_mit_clear_cmd(jm, 0.0f);
    return 0.0f;
  }

  if (jm->fault_limit_enabled != 0U) {
    if (!isfinite(jm->q_fault_min) || !isfinite(jm->q_fault_max) ||
        !(jm->q_fault_min < jm->q_fault_max) ||
        fb->position < jm->q_fault_min || fb->position > jm->q_fault_max) {
      jm->fault_latched = 1U;
      jm->trajectory_synced = 0U;
      if (jm->trajectory_enabled != 0U)
        jm->trajectory_state = JOINT_TRAJ_OUT_OF_RANGE;
      (void)PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
      jm->damp_lpf_initialized = 0U;
      joint_mit_clear_cmd(jm, 0.0f);
      return 0.0f;
    }
  }

  /* 3. 目标软限位裁剪 */
  float target =
      (jm->mode == JOINT_MIT_MODE_GRAVITY_FLOAT) ? fb->position : q_target;
  if (jm->limit_enabled != 0U) {
    if (!isfinite(jm->q_min) || !isfinite(jm->q_max) ||
        !(jm->q_min < jm->q_max)) {
      jm->fault_latched = 1U;
      PID_SmoothI_Reset(&jm->integral);
      joint_mit_clear_cmd(jm, 0.0f);
      return 0.0f;
    }
    target = fmaxf(jm->q_min, fminf(jm->q_max, target));
  }
  jm->q_target = target;

  /* 4. 失能态：清零 MIT 刚度/阻尼与输出，同步轨迹起点并按 tau_bleed 泄放积分 */
  if (fb->enabled == 0U) {
    if (jm->trajectory_enabled != 0U) {
      if (fb->position >= jm->trajectory.raw.limits.q_min &&
          fb->position <= jm->trajectory.raw.limits.q_max) {
        (void)Trajectory_Smoothed_Reset(&jm->trajectory, fb->position, 0.0f);
        jm->trajectory_synced = 1U;
        jm->trajectory_state = JOINT_TRAJ_READY;
      } else {
        jm->trajectory_synced = 0U;
        jm->trajectory_state = JOINT_TRAJ_WAIT_INIT;
      }
    } else {
      jm->trajectory_state = JOINT_TRAJ_OFF;
    }
    jm->trajectory_position_ref = fb->position;
    jm->trajectory_velocity_ff = 0.0f;
    jm->trajectory_acceleration_ref = 0.0f;
    (void)PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
    jm->damp_lpf_initialized = 0U;
    jm->damp_vel_err_filt = 0.0f;
    joint_mit_clear_cmd(jm, fb->position);
    jm->cmd.tau_integral = jm->integral.I_Output;
    jm->control_valid = 1U;
    return 0.0f;
  }

  /* 5. 选择当前混合 MIT 增益（启用调度且有效时走惯量调度，否则回退基础增益） */
  float kp_mit = jm->base_kp_mit;
  float kd_mit = jm->base_kd_mit;
  float kd_mcu = jm->base_kd_mcu;
  if (jm->inertia_sched_enabled != 0U && jm->inertia_state.valid != 0U) {
    kp_mit = jm->inertia_state.kp_mit;
    kd_mit = jm->inertia_state.kd_mit;
    kd_mcu = jm->inertia_state.kd_mcu;
    (void)Inertia_Sched_MIT_Apply_SmoothI(&jm->inertia_state, &jm->integral);
  }

  float p_des = fb->position;
  float v_des = 0.0f;
  float tau_damp_mcu = 0.0f;
  float tau_friction = 0.0f;
  float tau_integral = 0.0f;
  float tau_wall = 0.0f;

  if (jm->mode == JOINT_MIT_MODE_TRACK) {
    if (joint_mit_update_trajectory(jm, target, v_target_ext, a_target_ext,
                                    fb->position, dt_s) != 0) {
      jm->fault_latched = 1U;
      (void)PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
      jm->damp_lpf_initialized = 0U;
      joint_mit_clear_cmd(jm, 0.0f);
      return 0.0f;
    }
    p_des = jm->trajectory_position_ref;
    v_des = jm->trajectory_velocity_ff;

    if (jm->friction_enabled != 0U)
      tau_friction = Stribeck_Calculate(&jm->friction, v_des);

    float v_err = joint_mit_filter_vel_err(jm, v_des - fb->velocity, dt_s);
    tau_damp_mcu = joint_mit_clamp_sym(kd_mcu * v_err, jm->tau_damp_max);

    float tau_mit_pd_est =
        kp_mit * (p_des - fb->position) + kd_mit * (v_des - fb->velocity);
    float tau_other_total =
        tau_mit_pd_est + tau_ext_ff + tau_friction + tau_damp_mcu;
    tau_integral = PID_SmoothI_Step(&jm->integral, p_des - fb->position, dt_s,
                                    tau_other_total, jm->tau_total_max);
  } else if (jm->mode == JOINT_MIT_MODE_COMPLIANT) {
    float kps = jm->impedance_scale_set != 0U ? jm->kp_scale : 1.0f;
    float kds = jm->impedance_scale_set != 0U ? jm->kd_scale : 1.0f;
    kp_mit *= kps;
    kd_mit *= kds;
    kd_mcu *= kds;

    if (jm->trajectory_enabled != 0U &&
        fb->position >= jm->trajectory.raw.limits.q_min &&
        fb->position <= jm->trajectory.raw.limits.q_max) {
      (void)Trajectory_Smoothed_Reset(&jm->trajectory, fb->position, 0.0f);
      jm->trajectory_synced = 1U;
    } else {
      jm->trajectory_synced = 0U;
    }
    jm->trajectory_position_ref = fb->position;
    jm->trajectory_velocity_ff = 0.0f;
    jm->trajectory_acceleration_ref = 0.0f;
    jm->trajectory_state =
        jm->trajectory_enabled != 0U ? JOINT_TRAJ_WAIT_INIT : JOINT_TRAJ_OFF;

    p_des = (kp_mit > 0.0f) ? target : fb->position;
    v_des = 0.0f;
    float v_err = joint_mit_filter_vel_err(jm, -fb->velocity, dt_s);
    tau_damp_mcu = joint_mit_clamp_sym(kd_mcu * v_err, jm->tau_damp_max);
    tau_integral = PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
    tau_wall = joint_mit_soft_wall(jm, fb->position, fb->velocity);
  } else { /* JOINT_MIT_MODE_GRAVITY_FLOAT */
    kp_mit = 0.0f;
    kd_mit = 0.0f;
    jm->trajectory_synced = 0U;
    jm->trajectory_position_ref = fb->position;
    jm->trajectory_velocity_ff = 0.0f;
    jm->trajectory_acceleration_ref = 0.0f;
    jm->trajectory_state =
        jm->trajectory_enabled != 0U ? JOINT_TRAJ_WAIT_INIT : JOINT_TRAJ_OFF;

    p_des = fb->position;
    v_des = 0.0f;
    float v_err = joint_mit_filter_vel_err(jm, -fb->velocity, dt_s);
    float damp_limit =
        jm->tau_damp_max > 0.0f ? jm->tau_damp_max : jm->tau_total_max;
    float visc = (isfinite(jm->float_viscous_damping) &&
                  jm->float_viscous_damping > 0.0f)
                     ? jm->float_viscous_damping
                     : 0.0f;
    tau_damp_mcu = joint_mit_clamp_sym(visc * v_err, damp_limit);
    tau_integral = PID_SmoothI_Bleed(&jm->integral, dt_s, jm->tau_bleed_s);
    tau_wall = joint_mit_soft_wall(jm, fb->position, fb->velocity);
  }

  float tau_ff_raw =
      tau_ext_ff + tau_friction + tau_damp_mcu + tau_integral + tau_wall;
  float tau_ff = joint_mit_clamp_sym(tau_ff_raw, jm->tau_total_max);
  float tau_mit_pd_est =
      kp_mit * (p_des - fb->position) + kd_mit * (v_des - fb->velocity);
  float tau_total_est = tau_mit_pd_est + tau_ff;

  if (!isfinite(p_des) || !isfinite(v_des) || !isfinite(kp_mit) ||
      !isfinite(kd_mit) || !isfinite(tau_ff) || !isfinite(tau_total_est)) {
    jm->fault_latched = 1U;
    joint_mit_clear_cmd(jm, 0.0f);
    return 0.0f;
  }

  jm->cmd.p_des = p_des;
  jm->cmd.v_des = v_des;
  jm->cmd.kp_mit = fmaxf(0.0f, fminf(INERTIA_SCHED_MIT_KP_PROTO_MAX, kp_mit));
  jm->cmd.kd_mit = fmaxf(0.0f, fminf(INERTIA_SCHED_MIT_KD_PROTO_MAX, kd_mit));
  jm->cmd.tau_ff = tau_ff;
  jm->cmd.tau_damp_mcu = tau_damp_mcu;
  jm->cmd.tau_integral = tau_integral;
  jm->cmd.tau_friction = tau_friction;
  jm->cmd.tau_wall = tau_wall;
  jm->cmd.tau_ext_ff = tau_ext_ff;
  jm->cmd.tau_total_est = tau_total_est;
  jm->output = tau_ff;
  jm->control_valid = 1U;
  return tau_ff;
}

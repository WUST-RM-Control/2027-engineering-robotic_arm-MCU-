/**
 * @file pbd_player.c
 * @brief 示教再现轨迹播放器实现（无 RTOS 依赖，纯 SI 运算）
 */

#include "pbd_player.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PBD_PLAYER_CLAP_SETTLE_SPEED 0.05f
#define PBD_PLAYER_CLAP_SETTLE_PTP_RAD 0.004f
#define PBD_PLAYER_CLAP_SETTLE_MS 120U
#define PBD_PLAYER_CLAP_NOISE_MS 10U
#define PBD_PLAYER_CLAP_TIMEOUT_MS 2500U
#define PBD_PLAYER_CLAP_LOST_MS 30U
#define PBD_PLAYER_MIN_DT_S 1e-4f
#define PBD_PLAYER_VEL_ACC_EPS 1e-4f
#define PBD_PLAYER_START_SNAP_TOL_RAD 0.005f

static uint32_t fnv1a_feed(uint32_t h, uint8_t byte) {
  return (h ^ (uint32_t)byte) * 0x01000193UL;
}

static float clampf_val(float x, float lo, float hi) {
  return fmaxf(lo, fminf(hi, x));
}

/* 校验运行配置中的软限位、速度/加速度包络及归位参数是否有效。 */
static uint8_t config_valid(const pbd_player_config_t *cfg) {
  if (cfg == NULL || !isfinite(cfg->homing_min_duration_s) ||
      !(cfg->homing_min_duration_s > PBD_PLAYER_MIN_DT_S) ||
      !isfinite(cfg->homing_speed_scale) ||
      !(cfg->homing_speed_scale > 0.0f && cfg->homing_speed_scale <= 1.0f) ||
      !isfinite(cfg->homing_track_tol_rad) ||
      !(cfg->homing_track_tol_rad > 0.0f) ||
      !isfinite(cfg->speed_scale_override) ||
      !(cfg->speed_scale_override == 0.0f ||
        (cfg->speed_scale_override > 0.0f &&
         cfg->speed_scale_override <= 1.0f)) ||
      !isfinite(cfg->clap_empty_guard_rad) ||
      !isfinite(cfg->clap_open_tol_rad) || !(cfg->clap_open_tol_rad > 0.0f)) {
    return 0U;
  }
  for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
    if (!isfinite(cfg->q_min[i]) || !isfinite(cfg->q_max[i]) ||
        !(cfg->q_min[i] < cfg->q_max[i]) || !isfinite(cfg->v_max[i]) ||
        !(cfg->v_max[i] > 0.0f) || !isfinite(cfg->a_max[i]) ||
        !(cfg->a_max[i] > 0.0f)) {
      return 0U;
    }
  }
  return 1U;
}

static float resolve_speed_scale(const pbd_player_config_t *cfg,
                                 const pbd_step_t *step) {
  if (cfg->speed_scale_override > 0.0f && cfg->speed_scale_override <= 1.0f)
    return cfg->speed_scale_override;
  return step->speed_scale_default;
}

static uint8_t check_spline_knot_pair(const pbd_knot_t *k0,
                                      const pbd_knot_t *k1,
                                      quintic_seg7_t *seg) {
  const float dt = k0->duration_s;
  return (quintic_seg7_prepare(seg, k0->q, k0->v, k0->a, k1->q, k1->v, k1->a,
                               dt) == 0)
             ? 1U
             : 0U;
}

static void zero_va(pbd_player_t *player) {
  for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
    player->v_ref[i] = 0.0f;
    player->a_ref[i] = 0.0f;
  }
}

static void fill_output(const pbd_player_t *player, arm_work_mode_t mode,
                        uint8_t phase_id, uint8_t arm_active,
                        uint8_t dyn_active, uint8_t grip_req,
                        float clap_target, float clap_torque,
                        pbd_player_output_t *out) {
  out->arm_mode = mode;
  out->clap_state = player->clap;
  out->error = player->error;
  out->phase_id = phase_id;
  out->arm_active = arm_active;
  out->dynamic_ff_active = dyn_active;
  out->grip_requested = grip_req;
  out->clap_target_rad = clap_target;
  out->clap_torque_nm = clap_torque;
  memcpy(out->q_ref, player->q_ref, sizeof(out->q_ref));
  memcpy(out->v_ref, player->v_ref, sizeof(out->v_ref));
  memcpy(out->a_ref, player->a_ref, sizeof(out->a_ref));
}

/* 锁存异常故障并立即归零速度/加速度参考，保持当前位置防突变。 */
static void fault_stop(pbd_player_t *player, const pbd_player_config_t *cfg,
                       const float *q_meas, pbd_teach_error_t error) {
  player->error = error;
  player->state = PBD_PLAYER_FAULT;
  zero_va(player);
  if (q_meas != NULL && cfg != NULL) {
    for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
      if (isfinite(q_meas[i])) {
        player->q_ref[i] = clampf_val(q_meas[i], cfg->q_min[i], cfg->q_max[i]);
      }
    }
  }
}

/* 切换到当前 step_idx 对应的动作阶段（样条、闭爪或松爪），初始化段计时与首段多项式。 */
static uint8_t enter_step(pbd_player_t *player, uint32_t now_ms) {
  const pbd_step_t *step = &player->traj->steps[player->step_idx];
  player->settling = 0U;
  player->noisy = 0U;
  player->losing = 0U;
  player->step_start_ms = now_ms;

  if (step->action_type == (uint8_t)PBD_ACTION_SPLINE) {
    const pbd_knot_t *k0 = &player->traj->knots[step->knot_offset];
    const pbd_knot_t *k1 = &player->traj->knots[step->knot_offset + 1U];
    if (!check_spline_knot_pair(k0, k1, &player->active_seg)) {
      return 0U;
    }
    player->state = PBD_PLAYER_STEP_SPLINE;
    player->knot_cursor = step->knot_offset;
    player->play_time_us = 0ULL;
    memcpy(player->q_ref, k0->q, sizeof(player->q_ref));
    zero_va(player);
    return 1U;
  }
  if (step->action_type == (uint8_t)PBD_ACTION_GRASP_CLOSE) {
    player->state = PBD_PLAYER_STEP_GRASP;
    player->clap = PBD_CLAP_CLOSING;
    player->grasp_confirmed = 0U;
    zero_va(player);
    return 1U;
  }
  if (step->action_type == (uint8_t)PBD_ACTION_RELEASE) {
    player->state = PBD_PLAYER_STEP_RELEASE;
    player->clap = PBD_CLAP_OPEN;
    player->grasp_confirmed = 0U;
    zero_va(player);
    return 1U;
  }
  return 0U;
}

static void advance_or_complete(pbd_player_t *player, uint32_t now_ms) {
  ++player->step_idx;
  if (player->step_idx >= player->traj->step_count) {
    player->state = PBD_PLAYER_COMPLETED;
    zero_va(player);
    return;
  }
  if (!enter_step(player, now_ms)) {
    fault_stop(player, NULL, NULL, PBD_ERR_TRAJ_INVALID);
  }
}

/* 闭爪动作阶段：在确认窗内按 120 ms/0.004 rad 峰峰值判稳，空抓或超时转 FAULT。 */
static void step_grasp_close(pbd_player_t *player,
                             const pbd_player_config_t *cfg,
                             const pbd_step_t *step,
                             const pbd_player_input_t *in) {
  const uint32_t now = in->now_ms;
  const uint8_t empty = in->clap_q >= cfg->clap_empty_guard_rad ? 1U : 0U;
  const uint8_t in_window = (in->clap_q >= step->clap_confirm_min_rad &&
                             in->clap_q <= step->clap_confirm_max_rad)
                                ? 1U
                                : 0U;

  if (empty == 0U && in_window == 0U) {
    player->settling = 0U;
    player->noisy = 0U;
  } else {
    if (player->settling != 0U) {
      if (in->clap_q < player->settle_q_min)
        player->settle_q_min = in->clap_q;
      if (in->clap_q > player->settle_q_max)
        player->settle_q_max = in->clap_q;
      if (player->settle_q_max - player->settle_q_min >
          PBD_PLAYER_CLAP_SETTLE_PTP_RAD) {
        player->settle_start_ms = now;
        player->settle_q_min = in->clap_q;
        player->settle_q_max = in->clap_q;
        player->noisy = 0U;
        if (fabsf(in->clap_v) > PBD_PLAYER_CLAP_SETTLE_SPEED)
          player->settling = 0U;
      }
    }
    if (fabsf(in->clap_v) <= PBD_PLAYER_CLAP_SETTLE_SPEED) {
      if (player->noisy != 0U &&
          now - player->noisy_start_ms >= PBD_PLAYER_CLAP_NOISE_MS) {
        player->settling = 0U;
      }
      if (player->settling == 0U) {
        player->settle_start_ms = now;
        player->settle_q_min = in->clap_q;
        player->settle_q_max = in->clap_q;
        player->settling = 1U;
      }
      player->noisy = 0U;
      if (now - player->settle_start_ms >= PBD_PLAYER_CLAP_SETTLE_MS) {
        if (empty != 0U) {
          player->clap = PBD_CLAP_EMPTY;
          fault_stop(player, cfg, in->q_meas, PBD_ERR_GRASP_EMPTY);
        } else {
          player->clap = PBD_CLAP_GRASP_HOLD;
          player->grasp_confirmed = 1U;
          advance_or_complete(player, now);
        }
        return;
      }
    } else if (player->noisy == 0U) {
      player->noisy_start_ms = now;
      player->noisy = 1U;
    } else if (now - player->noisy_start_ms >= PBD_PLAYER_CLAP_NOISE_MS) {
      player->settling = 0U;
    }
  }

  if (now - player->step_start_ms >= PBD_PLAYER_CLAP_TIMEOUT_MS) {
    player->clap = PBD_CLAP_FAULT;
    fault_stop(player, cfg, in->q_meas, PBD_ERR_GRASP_TIMEOUT);
  }
}

/* 松爪动作阶段：确认夹爪回到张开容差内并停稳 120 ms 后推进至完成态。 */
static void step_release(pbd_player_t *player, const pbd_player_config_t *cfg,
                         const pbd_step_t *step, const pbd_player_input_t *in) {
  const uint32_t now = in->now_ms;
  const uint8_t in_open =
      (fabsf(in->clap_q - step->clap_target_rad) <= cfg->clap_open_tol_rad)
          ? 1U
          : 0U;
  if (in_open == 0U) {
    player->settling = 0U;
    player->noisy = 0U;
  } else if (fabsf(in->clap_v) <= PBD_PLAYER_CLAP_SETTLE_SPEED) {
    if (player->noisy != 0U &&
        now - player->noisy_start_ms >= PBD_PLAYER_CLAP_NOISE_MS) {
      player->settling = 0U;
    }
    if (player->settling == 0U) {
      player->settle_start_ms = now;
      player->settling = 1U;
    }
    player->noisy = 0U;
    if (now - player->settle_start_ms >= PBD_PLAYER_CLAP_SETTLE_MS) {
      player->clap = PBD_CLAP_OPEN;
      advance_or_complete(player, now);
      return;
    }
  } else if (player->noisy == 0U) {
    player->noisy_start_ms = now;
    player->noisy = 1U;
  } else if (now - player->noisy_start_ms >= PBD_PLAYER_CLAP_NOISE_MS) {
    player->settling = 0U;
  }

  if (now - player->step_start_ms >= PBD_PLAYER_CLAP_TIMEOUT_MS) {
    player->clap = PBD_CLAP_FAULT;
    fault_stop(player, cfg, in->q_meas, PBD_ERR_GRASP_TIMEOUT);
  }
}

uint32_t pbd_player_expected_model_hash32(uint32_t urdf_hash32,
                                          const float zero_offsets[8]) {
  if (zero_offsets == NULL)
    return 0U;
  uint32_t h = 0x811C9DC5UL;
  h = fnv1a_feed(h, (uint8_t)((urdf_hash32 >> 24U) & 0xFFU));
  h = fnv1a_feed(h, (uint8_t)((urdf_hash32 >> 16U) & 0xFFU));
  h = fnv1a_feed(h, (uint8_t)((urdf_hash32 >> 8U) & 0xFFU));
  h = fnv1a_feed(h, (uint8_t)(urdf_hash32 & 0xFFU));
  for (unsigned i = 0U; i < 8U; ++i) {
    const float f = (zero_offsets[i] == 0.0f) ? 0.0f : zero_offsets[i];
    uint32_t bits = 0U;
    memcpy(&bits, &f, sizeof(bits));
    h = fnv1a_feed(h, (uint8_t)(bits & 0xFFU));
    h = fnv1a_feed(h, (uint8_t)((bits >> 8U) & 0xFFU));
    h = fnv1a_feed(h, (uint8_t)((bits >> 16U) & 0xFFU));
    h = fnv1a_feed(h, (uint8_t)((bits >> 24U) & 0xFFU));
  }
  return h;
}

int pbd_player_precheck(const pbd_trajectory_t *traj,
                        uint32_t expected_model_hash32,
                        const pbd_player_config_t *cfg) {
  if (traj == NULL || expected_model_hash32 == 0U || !config_valid(cfg))
    return -1;
  if (traj->magic != PBD_TRAJ_MAGIC ||
      traj->model_hash32 != expected_model_hash32 || traj->step_count == 0U ||
      traj->total_knots < 2U || traj->steps == NULL || traj->knots == NULL) {
    return -1;
  }
  for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
    if (!isfinite(traj->max_v[i]) || traj->max_v[i] < 0.0f ||
        traj->max_v[i] > cfg->v_max[i] + PBD_PLAYER_VEL_ACC_EPS ||
        !isfinite(traj->max_a[i]) || traj->max_a[i] < 0.0f ||
        traj->max_a[i] > cfg->a_max[i] + PBD_PLAYER_VEL_ACC_EPS) {
      return -1;
    }
  }
  if (traj->steps[0].action_type != (uint8_t)PBD_ACTION_SPLINE)
    return -1;

  uint8_t has_prev_end = 0U;
  float prev_end_q[PBD_TRAJ_AXES] = {0};

  for (uint16_t s = 0U; s < traj->step_count; ++s) {
    const pbd_step_t *st = &traj->steps[s];
    if (!isfinite(st->speed_scale_default) ||
        !(st->speed_scale_default > 0.0f && st->speed_scale_default <= 1.0f) ||
        !isfinite(st->track_tol_rad) || !(st->track_tol_rad > 0.0f) ||
        !isfinite(st->clap_target_rad)) {
      return -1;
    }
    if (st->action_type == (uint8_t)PBD_ACTION_SPLINE) {
      if (st->knot_count < 2U ||
          (uint32_t)st->knot_offset + (uint32_t)st->knot_count >
              (uint32_t)traj->total_knots) {
        return -1;
      }
      for (uint16_t k = 0U; k < st->knot_count; ++k) {
        const pbd_knot_t *kn = &traj->knots[st->knot_offset + k];
        if (!isfinite(kn->t_start_s) || !isfinite(kn->duration_s))
          return -1;
        if (k == 0U && fabsf(kn->t_start_s) > 1e-5f)
          return -1;
        if (k + 1U < st->knot_count) {
          const pbd_knot_t *nxt = &traj->knots[st->knot_offset + k + 1U];
          if (!(kn->duration_s > PBD_PLAYER_MIN_DT_S) ||
              fabsf(nxt->t_start_s - (kn->t_start_s + kn->duration_s)) > 1e-3f) {
            return -1;
          }
        } else if (fabsf(kn->duration_s) > 1e-6f) {
          return -1;
        }
        for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
          if (!isfinite(kn->q[i]) || !isfinite(kn->v[i]) ||
              !isfinite(kn->a[i]) || kn->q[i] < cfg->q_min[i] ||
              kn->q[i] > cfg->q_max[i] ||
              fabsf(kn->v[i]) > cfg->v_max[i] + PBD_PLAYER_VEL_ACC_EPS ||
              fabsf(kn->a[i]) > cfg->a_max[i] + PBD_PLAYER_VEL_ACC_EPS) {
            return -1;
          }
        }
      }
      const pbd_knot_t *start_kn = &traj->knots[st->knot_offset];
      if (has_prev_end != 0U) {
        for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
          if (fabsf(start_kn->q[i] - prev_end_q[i]) > 2e-3f)
            return -1;
        }
      }
      const pbd_knot_t *end_kn =
          &traj->knots[st->knot_offset + st->knot_count - 1U];
      memcpy(prev_end_q, end_kn->q, sizeof(prev_end_q));
      has_prev_end = 1U;
    } else if (st->action_type == (uint8_t)PBD_ACTION_GRASP_CLOSE) {
      if (!isfinite(st->clap_torque_nm) || !(st->clap_torque_nm > 0.0f) ||
          !isfinite(st->clap_confirm_min_rad) ||
          !isfinite(st->clap_confirm_max_rad) ||
          !(st->clap_confirm_min_rad < st->clap_confirm_max_rad) ||
          st->clap_confirm_max_rad > cfg->clap_empty_guard_rad) {
        return -1;
      }
    } else if (st->action_type != (uint8_t)PBD_ACTION_RELEASE) {
      return -1;
    }
  }
  return 0;
}

void pbd_player_reset(pbd_player_t *player) {
  if (player == NULL)
    return;
  memset(player, 0, sizeof(*player));
}

int pbd_player_start(pbd_player_t *player, const pbd_trajectory_t *traj,
                     uint32_t expected_model_hash32,
                     const pbd_player_config_t *cfg,
                     const float q_meas[PBD_TRAJ_AXES], float clap_q,
                     uint32_t now_ms) {
  if (player == NULL)
    return -1;
  pbd_player_reset(player);
  if (pbd_player_precheck(traj, expected_model_hash32, cfg) != 0 ||
      q_meas == NULL || !isfinite(clap_q)) {
    player->state = PBD_PLAYER_FAULT;
    player->error = PBD_ERR_TRAJ_INVALID;
    return -1;
  }

  float q0[PBD_TRAJ_AXES] = {0};
  const float zero7[PBD_TRAJ_AXES] = {0};
  for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
    if (!isfinite(q_meas[i]) ||
        q_meas[i] < cfg->q_min[i] - PBD_PLAYER_START_SNAP_TOL_RAD ||
        q_meas[i] > cfg->q_max[i] + PBD_PLAYER_START_SNAP_TOL_RAD) {
      player->state = PBD_PLAYER_FAULT;
      player->error = PBD_ERR_TRAJ_INVALID;
      return -1;
    }
    q0[i] = clampf_val(q_meas[i], cfg->q_min[i], cfg->q_max[i]);
  }

  const float *q_goal0 = traj->knots[traj->steps[0].knot_offset].q;
  const float t_home = quintic_homing_duration(
      q0, q_goal0, cfg->v_max, cfg->a_max, cfg->homing_min_duration_s);
  if (!(t_home > 0.0f) ||
      quintic_seg7_prepare(&player->active_seg, q0, zero7, zero7, q_goal0,
                           zero7, zero7, t_home) != 0) {
    player->state = PBD_PLAYER_FAULT;
    player->error = PBD_ERR_TRAJ_INVALID;
    return -1;
  }

  player->traj = traj;
  player->state = PBD_PLAYER_HOMING;
  player->clap = PBD_CLAP_OPEN;
  player->error = PBD_ERR_NONE;
  player->step_idx = 0U;
  player->knot_cursor = traj->steps[0].knot_offset;
  player->play_time_us = 0ULL;
  player->step_start_ms = now_ms;
  memcpy(player->q_ref, q0, sizeof(player->q_ref));
  zero_va(player);
  return 0;
}

void pbd_player_step(pbd_player_t *player, const pbd_player_config_t *cfg,
                     const pbd_player_input_t *in, pbd_player_output_t *out) {
  if (player == NULL || cfg == NULL || in == NULL || out == NULL)
    return;
  memset(out, 0, sizeof(*out));

  if (in->enabled == 0U) {
    pbd_player_reset(player);
    out->arm_mode = ARM_MODE_IDLE;
    return;
  }

  if (player->state == PBD_PLAYER_IDLE || player->traj == NULL) {
    fill_output(player, ARM_MODE_IDLE, 0U, 0U, 0U, 0U, 0.0f, 0.0f, out);
    return;
  }

  if (player->state == PBD_PLAYER_FAULT) {
    fill_output(player, ARM_MODE_FAULT_HOLD, 0U, 0U, 0U,
                player->grasp_confirmed, 0.0f, 0.0f, out);
    return;
  }

  if (player->state == PBD_PLAYER_COMPLETED ||
      player->state == PBD_PLAYER_ABORTED) {
    const float clap_t =
        (player->step_idx < player->traj->step_count)
            ? player->traj->steps[player->step_idx].clap_target_rad
            : player->traj->steps[player->traj->step_count - 1U]
                  .clap_target_rad;
    const float clap_tau =
        (player->step_idx < player->traj->step_count)
            ? player->traj->steps[player->step_idx].clap_torque_nm
            : player->traj->steps[player->traj->step_count - 1U].clap_torque_nm;
    fill_output(player, ARM_MODE_HOLD, PBD_PHASE_APPROACH, 0U, 0U,
                player->grasp_confirmed, clap_t, clap_tau, out);
    return;
  }

  if (in->play_active == 0U) {
    /* 拨回 N 档或退出播放滚轮区：保留已确认持握状态，无冲击刹停到 HOLD。 */
    const pbd_step_t *abort_st =
        (player->step_idx < player->traj->step_count)
            ? &player->traj->steps[player->step_idx]
            : &player->traj->steps[player->traj->step_count - 1U];
    player->state = PBD_PLAYER_ABORTED;
    zero_va(player);
    if (player->clap == PBD_CLAP_CLOSING)
      player->clap = PBD_CLAP_OPEN;
    fill_output(player, ARM_MODE_HOLD, abort_st->phase_id, 0U, 0U,
                player->grasp_confirmed, abort_st->clap_target_rad,
                abort_st->clap_torque_nm, out);
    return;
  }

  if (in->arm_healthy == 0U || in->clap_healthy == 0U ||
      !isfinite(in->clap_q) || !isfinite(in->clap_v) || in->dt_us == 0U ||
      !config_valid(cfg)) {
    fault_stop(player, cfg, in->q_meas, PBD_ERR_FEEDBACK);
    fill_output(player, ARM_MODE_FAULT_HOLD, 0U, 0U, 0U,
                player->grasp_confirmed, 0.0f, 0.0f, out);
    return;
  }

  const pbd_step_t *cur_step = &player->traj->steps[player->step_idx];
  const float track_tol = (player->state == PBD_PLAYER_HOMING)
                              ? cfg->homing_track_tol_rad
                              : cur_step->track_tol_rad;

  /* 跟踪看门狗：核对当前七轴实测姿态相对上一拍参考的偏差。 */
  for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
    if (!isfinite(in->q_meas[i]) ||
        fabsf(in->q_meas[i] - player->q_ref[i]) > track_tol) {
      fault_stop(player, cfg, in->q_meas, PBD_ERR_TRACK_ERROR);
      fill_output(player, ARM_MODE_FAULT_HOLD, cur_step->phase_id, 0U, 0U,
                  player->grasp_confirmed, cur_step->clap_target_rad,
                  cur_step->clap_torque_nm, out);
      return;
    }
  }

  /* 拖入段防脱落监测：一旦在 INSERT 期间连续 30 ms 越过空抓警戒角则紧急冻结。 */
  if (player->state == PBD_PLAYER_STEP_SPLINE &&
      cur_step->phase_id == (uint8_t)PBD_PHASE_INSERT &&
      player->grasp_confirmed != 0U) {
    if (in->clap_q < cfg->clap_empty_guard_rad) {
      player->losing = 0U;
    } else if (player->losing == 0U) {
      player->lost_start_ms = in->now_ms;
      player->losing = 1U;
    } else if (in->now_ms - player->lost_start_ms >= PBD_PLAYER_CLAP_LOST_MS) {
      player->clap = PBD_CLAP_EMPTY;
      fault_stop(player, cfg, in->q_meas, PBD_ERR_GRASP_LOST);
      fill_output(player, ARM_MODE_FAULT_HOLD, cur_step->phase_id, 0U, 0U, 1U,
                  cur_step->clap_target_rad, cur_step->clap_torque_nm, out);
      return;
    }
  }

  if (player->state == PBD_PLAYER_HOMING) {
    const float scale = cfg->homing_speed_scale;
    uint64_t delta_us = (uint64_t)roundf((float)in->dt_us * scale);
    if (delta_us == 0ULL)
      delta_us = 1ULL;
    player->play_time_us += delta_us;
    const float t_s = (float)player->play_time_us * 1e-6f;
    if (t_s >= player->active_seg.duration_s) {
      (void)quintic_seg7_eval(&player->active_seg,
                              player->active_seg.duration_s, scale,
                              player->q_ref, player->v_ref, player->a_ref);
      zero_va(player);
      if (!enter_step(player, in->now_ms)) {
        fault_stop(player, cfg, in->q_meas, PBD_ERR_TRAJ_INVALID);
        fill_output(player, ARM_MODE_FAULT_HOLD, 0U, 0U, 0U, 0U, 0.0f, 0.0f,
                    out);
        return;
      }
      fill_output(player, ARM_MODE_PLAYBACK, player->traj->steps[0].phase_id,
                  1U, 1U, 0U, player->traj->steps[0].clap_target_rad,
                  player->traj->steps[0].clap_torque_nm, out);
      return;
    }
    (void)quintic_seg7_eval(&player->active_seg, t_s, scale, player->q_ref,
                            player->v_ref, player->a_ref);
    for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
      player->q_ref[i] = clampf_val(player->q_ref[i], cfg->q_min[i], cfg->q_max[i]);
    }
    fill_output(player, ARM_MODE_HOMING, 0U, 1U, 1U, 0U,
                player->traj->steps[0].clap_target_rad,
                player->traj->steps[0].clap_torque_nm, out);
    return;
  }

  if (player->state == PBD_PLAYER_STEP_SPLINE) {
    const float scale = resolve_speed_scale(cfg, cur_step);
    uint64_t delta_us = (uint64_t)roundf((float)in->dt_us * scale);
    if (delta_us == 0ULL)
      delta_us = 1ULL;
    player->play_time_us += delta_us;
    const float t_s = (float)player->play_time_us * 1e-6f;
    const uint16_t end_idx =
        (uint16_t)(cur_step->knot_offset + cur_step->knot_count - 1U);
    const pbd_knot_t *end_kn = &player->traj->knots[end_idx];

    if (t_s >= end_kn->t_start_s) {
      memcpy(player->q_ref, end_kn->q, sizeof(player->q_ref));
      zero_va(player);
      const uint8_t done_phase = cur_step->phase_id;
      const float clap_t = cur_step->clap_target_rad;
      const float clap_tau = cur_step->clap_torque_nm;
      advance_or_complete(player, in->now_ms);
      if (player->state == PBD_PLAYER_FAULT) {
        fill_output(player, ARM_MODE_FAULT_HOLD, done_phase, 0U, 0U,
                    player->grasp_confirmed, clap_t, clap_tau, out);
      } else if (player->state == PBD_PLAYER_COMPLETED) {
        fill_output(player, ARM_MODE_HOLD, done_phase, 0U, 0U,
                    player->grasp_confirmed, clap_t, clap_tau, out);
      } else {
        const pbd_step_t *next_st = &player->traj->steps[player->step_idx];
        const uint8_t next_grip =
            (next_st->action_type == (uint8_t)PBD_ACTION_GRASP_CLOSE ||
             player->grasp_confirmed != 0U)
                ? 1U
                : 0U;
        fill_output(player, ARM_MODE_PLAYBACK, next_st->phase_id, 1U, 1U,
                    next_grip, next_st->clap_target_rad, next_st->clap_torque_nm,
                    out);
      }
      return;
    }

    uint8_t seg_changed = 0U;
    while (player->knot_cursor + 1U < end_idx &&
           t_s >= player->traj->knots[player->knot_cursor + 1U].t_start_s) {
      ++player->knot_cursor;
      seg_changed = 1U;
    }
    if (seg_changed != 0U) {
      const pbd_knot_t *k0 = &player->traj->knots[player->knot_cursor];
      const pbd_knot_t *k1 = &player->traj->knots[player->knot_cursor + 1U];
      if (!check_spline_knot_pair(k0, k1, &player->active_seg)) {
        fault_stop(player, cfg, in->q_meas, PBD_ERR_TRAJ_INVALID);
        fill_output(player, ARM_MODE_FAULT_HOLD, cur_step->phase_id, 0U, 0U,
                    player->grasp_confirmed, cur_step->clap_target_rad,
                    cur_step->clap_torque_nm, out);
        return;
      }
    }
    const float t_local = t_s - player->traj->knots[player->knot_cursor].t_start_s;
    (void)quintic_seg7_eval(&player->active_seg, t_local, scale, player->q_ref,
                            player->v_ref, player->a_ref);
    for (unsigned i = 0U; i < PBD_TRAJ_AXES; ++i) {
      player->q_ref[i] = clampf_val(player->q_ref[i], cfg->q_min[i], cfg->q_max[i]);
    }
    fill_output(player, ARM_MODE_PLAYBACK, cur_step->phase_id, 1U, 1U,
                player->grasp_confirmed, cur_step->clap_target_rad,
                cur_step->clap_torque_nm, out);
    return;
  }

  if (player->state == PBD_PLAYER_STEP_GRASP) {
    step_grasp_close(player, cfg, cur_step, in);
    if (player->state == PBD_PLAYER_FAULT) {
      fill_output(player, ARM_MODE_FAULT_HOLD, cur_step->phase_id, 0U, 0U, 1U,
                  cur_step->clap_target_rad, cur_step->clap_torque_nm, out);
    } else if (player->state == PBD_PLAYER_COMPLETED) {
      fill_output(player, ARM_MODE_HOLD, cur_step->phase_id, 0U, 0U,
                  player->grasp_confirmed, cur_step->clap_target_rad,
                  cur_step->clap_torque_nm, out);
    } else {
      const pbd_step_t *st = &player->traj->steps[player->step_idx];
      fill_output(player, ARM_MODE_PLAYBACK, st->phase_id, 1U, 1U, 1U,
                  st->clap_target_rad, st->clap_torque_nm, out);
    }
    return;
  }

  if (player->state == PBD_PLAYER_STEP_RELEASE) {
    step_release(player, cfg, cur_step, in);
    if (player->state == PBD_PLAYER_FAULT) {
      fill_output(player, ARM_MODE_FAULT_HOLD, cur_step->phase_id, 0U, 0U, 0U,
                  cur_step->clap_target_rad, cur_step->clap_torque_nm, out);
    } else if (player->state == PBD_PLAYER_COMPLETED) {
      fill_output(player, ARM_MODE_HOLD, cur_step->phase_id, 0U, 0U, 0U,
                  cur_step->clap_target_rad, cur_step->clap_torque_nm, out);
    } else {
      const pbd_step_t *st = &player->traj->steps[player->step_idx];
      fill_output(player, ARM_MODE_PLAYBACK, st->phase_id, 1U, 1U, 0U,
                  st->clap_target_rad, st->clap_torque_nm, out);
    }
  }
}

/**
 * @file quintic_traj.c
 * @brief 7 轴分段五次 Hermite 多项式求值与静止到静止同步归位规划实现
 */

#include "quintic_traj.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define QUINTIC_MIN_DURATION_S 1e-4f
/* 10 / sqrt(3) 对应静止到静止五次曲线最大加速度系数 */
#define QUINTIC_REST_ACCEL_COEFF 5.773502691896258f
/* 15 / 8 对应静止到静止五次曲线最大速度系数 */
#define QUINTIC_REST_VEL_COEFF 1.875f
/* 留出极小浮点舍入余量，防止峰值刚好踩线触发下游严格限幅故障 */
#define QUINTIC_HOMING_SAFETY_MARGIN 1.001f

static uint8_t quintic_vec7_finite(const float v[QUINTIC_TRAJ_AXES]) {
  if (v == NULL)
    return 0U;
  for (unsigned i = 0U; i < QUINTIC_TRAJ_AXES; ++i) {
    if (!isfinite(v[i]))
      return 0U;
  }
  return 1U;
}

int quintic_seg7_prepare(quintic_seg7_t *seg, const float q0[QUINTIC_TRAJ_AXES],
                         const float v0[QUINTIC_TRAJ_AXES],
                         const float a0[QUINTIC_TRAJ_AXES],
                         const float q1[QUINTIC_TRAJ_AXES],
                         const float v1[QUINTIC_TRAJ_AXES],
                         const float a1[QUINTIC_TRAJ_AXES], float duration_s) {
  if (seg == NULL)
    return -1;
  memset(seg, 0, sizeof(*seg));

  if (!quintic_vec7_finite(q0) || !quintic_vec7_finite(v0) ||
      !quintic_vec7_finite(a0) || !quintic_vec7_finite(q1) ||
      !quintic_vec7_finite(v1) || !quintic_vec7_finite(a1) ||
      !isfinite(duration_s) || duration_s <= QUINTIC_MIN_DURATION_S) {
    return -1;
  }

  const float t = duration_s;
  const float t2 = t * t;
  for (unsigned i = 0U; i < QUINTIC_TRAJ_AXES; ++i) {
    const float dq = q1[i] - q0[i];
    const float v0t = v0[i] * t;
    const float v1t = v1[i] * t;
    const float a0t2 = a0[i] * t2;
    const float a1t2 = a1[i] * t2;

    quintic_poly1d_t *p = &seg->axes[i];
    p->c0 = q0[i];
    p->c1 = v0t;
    p->c2 = 0.5f * a0t2;
    p->c3 = 10.0f * dq - (6.0f * v0t + 4.0f * v1t) - 0.5f * (3.0f * a0t2 - a1t2);
    p->c4 = -15.0f * dq + (8.0f * v0t + 7.0f * v1t) + 0.5f * (3.0f * a0t2 - 2.0f * a1t2);
    p->c5 = 6.0f * dq - 3.0f * (v0t + v1t) - 0.5f * (a0t2 - a1t2);

    if (!isfinite(p->c0) || !isfinite(p->c1) || !isfinite(p->c2) ||
        !isfinite(p->c3) || !isfinite(p->c4) || !isfinite(p->c5)) {
      memset(seg, 0, sizeof(*seg));
      return -1;
    }
  }

  seg->duration_s = t;
  seg->valid = 1U;
  return 0;
}

int quintic_seg7_eval(const quintic_seg7_t *seg, float t_local_s,
                      float speed_scale, float q[QUINTIC_TRAJ_AXES],
                      float v[QUINTIC_TRAJ_AXES], float a[QUINTIC_TRAJ_AXES]) {
  if (seg == NULL || seg->valid == 0U || q == NULL || v == NULL || a == NULL ||
      !isfinite(t_local_s) || !isfinite(speed_scale) || speed_scale <= 0.0f ||
      speed_scale > 1.0f || !isfinite(seg->duration_s) ||
      seg->duration_s <= QUINTIC_MIN_DURATION_S) {
    return -1;
  }

  float tau = t_local_s / seg->duration_s;
  if (tau <= 0.0f) {
    tau = 0.0f;
  } else if (tau >= 1.0f) {
    tau = 1.0f;
  }

  const float inv_t = speed_scale / seg->duration_s;
  const float inv_t2 = inv_t * inv_t;

  for (unsigned i = 0U; i < QUINTIC_TRAJ_AXES; ++i) {
    const quintic_poly1d_t *p = &seg->axes[i];
    /* Horner 嵌套求 P(tau)、P'(tau) 与 P''(tau) */
    const float pos =
        ((((p->c5 * tau + p->c4) * tau + p->c3) * tau + p->c2) * tau + p->c1) *
            tau +
        p->c0;
    const float dpos =
        (((5.0f * p->c5 * tau + 4.0f * p->c4) * tau + 3.0f * p->c3) * tau +
         2.0f * p->c2) *
            tau +
        p->c1;
    const float ddpos =
        ((20.0f * p->c5 * tau + 12.0f * p->c4) * tau + 6.0f * p->c3) * tau +
        2.0f * p->c2;

    q[i] = pos;
    v[i] = dpos * inv_t;
    a[i] = ddpos * inv_t2;
  }
  return 0;
}

float quintic_homing_duration(const float q0[QUINTIC_TRAJ_AXES],
                              const float q1[QUINTIC_TRAJ_AXES],
                              const float v_max[QUINTIC_TRAJ_AXES],
                              const float a_max[QUINTIC_TRAJ_AXES],
                              float min_duration_s) {
  if (!quintic_vec7_finite(q0) || !quintic_vec7_finite(q1) ||
      !quintic_vec7_finite(v_max) || !quintic_vec7_finite(a_max) ||
      !isfinite(min_duration_s) || min_duration_s <= QUINTIC_MIN_DURATION_S) {
    return -1.0f;
  }

  float duration = min_duration_s;
  for (unsigned i = 0U; i < QUINTIC_TRAJ_AXES; ++i) {
    if (v_max[i] <= 0.0f || a_max[i] <= 0.0f)
      return -1.0f;
    const float dq = fabsf(q1[i] - q0[i]);
    if (dq == 0.0f)
      continue;
    const float t_v =
        (QUINTIC_REST_VEL_COEFF * dq / v_max[i]) * QUINTIC_HOMING_SAFETY_MARGIN;
    const float t_a = sqrtf((QUINTIC_REST_ACCEL_COEFF * dq) / a_max[i]) *
                      QUINTIC_HOMING_SAFETY_MARGIN;
    const float t_axis = fmaxf(t_v, t_a);
    if (!isfinite(t_axis))
      return -1.0f;
    if (t_axis > duration)
      duration = t_axis;
  }
  return duration;
}

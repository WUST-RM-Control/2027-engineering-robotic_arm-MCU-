#include "Inertia_scheduling.h"
#include <math.h>
#include <string.h>

/* Generated from output/static_calib/v1_1v1_2_static_calib.urdf via CppADCodeGen (C99 float).
 * Computes M_diag(q) = diag(CRBA(q)) for [Yaw, Pitch1, Pitch2, J4, J5, J6, J7]. */
static void crba_diag_forward_zero(const float x[INERTIA_SCHED_NQ],
                                   float y[INERTIA_SCHED_NQ]) {
  float v[35];

  v[0] = -1 * sinf(x[1]);
  v[1] = 0 - v[0];
  v[2] = cosf(x[6]);
  v[3] = sinf(x[6]);
  v[4] = 0 - v[3];
  v[5] = (-0.0019532500000000001f * v[2] + 9.6860000000000004e-05f * v[4]) * v[2];
  v[6] = -0.0019532500000000001f * v[3] + 9.6860000000000004e-05f * v[2];
  v[7] = v[6] * v[3];
  v[8] = 0.00080846589413800004f * v[2] + -1.2556122131100001e-05f * v[4];
  v[9] = 0.000354620421892f - v[8];
  v[10] = 0.031699999999999999f + 0.00080846589413800004f * v[3] + -1.2556122131100001e-05f * v[2];
  v[11] = 0.030059742428f - v[10];
  v[12] = 5.486e-05f + 0.00267257f + v[7] + 0.090296265527675668f * (0.0025873249076787969f + v[9] * v[9]);
  v[7] = 0.00011791f + 0.00267257f + -0.0023797200000000001f - v[5] - v[7] + 0.090296265527675668f * (v[9] * v[9] + v[11] * v[11]) - v[12];
  v[5] = 0.00010383f + 0.00267257f + v[5] + 0.090296265527675668f * (0.0025873249076787969f + v[11] * v[11]) - v[12];
  v[13] = -1 * sinf(x[5]);
  v[14] = cosf(x[5]);
  v[4] = 1.9000000000000001e-07f * v[2] + -7.0400000000000004e-06f * v[4] + -3.5200000000000002e-06f * v[3] - -0.0045929876096474599f * v[9];
  v[15] = v[13] * v[7] + v[14] * v[4];
  v[4] = v[13] * v[4] + v[14] * v[5];
  v[16] = v[15] * v[13] + v[4] * v[14];
  v[8] = 4.1216827641386401e-05f + 0.88377198520749878f * v[8];
  v[17] = 0.037499999999999999f + 0.033099028823245086f * v[13] + v[14] * v[8];
  v[18] = 0.0103752150827f - v[17];
  v[19] = -1 * -1 * (1 - v[14]) + v[14];
  v[10] = -0.025000000000000001f + v[19] * (0.0034937841875803607f + 0.88377198520749878f * v[10]);
  v[20] = 0.023803180649799999f - v[10];
  v[21] = 0 - v[13];
  v[22] = 0.17800003f + 0.033099028823245086f * v[14] + v[21] * v[8];
  v[23] = 0.14823322947500001f - v[22];
  v[24] = 0.0020256100000000002f + v[12] + 0.49616267741899167f * (v[23] * v[23] + v[18] * v[18]);
  v[5] = 0.0011266900000000001f + v[7] + v[5] - v[16] + v[12] + 0.49616267741899167f * (v[18] * v[18] + v[20] * v[20]) - v[24];
  v[16] = 0.0024785300000000001f + v[16] + v[12] + 0.49616267741899167f * (v[23] * v[23] + v[20] * v[20]);
  v[7] = v[16] - v[24];
  v[25] = sinf(x[4]);
  v[26] = 0 - v[25];
  v[27] = cosf(x[4]);
  v[3] = 6.8999999999999996e-07f + 1.9000000000000001e-07f * v[3] + -7.0400000000000004e-06f * v[2] - -3.5200000000000002e-06f * v[2] - -0.0045929876096474599f * v[11];
  v[28] = v[19] * 2.0f * v[3];
  v[11] = -4.8430000000000002e-05f + v[6] * v[2] - 0.090296265527675668f * v[9] * v[11];
  v[19] = v[19] * (v[11] + v[11]);
  v[9] = -0.00012354999999999999f + v[28] * v[14] + v[19] * v[21] - ((-v[13]) * v[11] + v[14] * v[3]) - 0.49616267741899167f * v[23] * v[20];
  v[6] = v[26] * v[5] + v[27] * 2.0f * v[9];
  v[2] = v[6] * v[26];
  v[17] = -0.038124999999999999f + 0.0058560188040775079f + 0.43557615361227148f * v[17];
  v[29] = -0.0064193897847600002f - v[17];
  v[22] = 0.083666369542754304f + 0.43557615361227148f * v[22];
  v[10] = 0.013435082778622065f + 0.43557615361227148f * v[10];
  v[30] = v[26] * v[22] + v[27] * v[10];
  v[31] = 0.010134711592899999f - v[30];
  v[5] = 0.00050821999999999998f + v[5] + v[7] - v[7] - v[2] + v[24] + 0.47045379944904037f * (v[29] * v[29] + v[31] * v[31]);
  v[25] = 0.089999999999999997f + v[27] * v[22] + v[25] * v[10];
  v[32] = 0.055331442460100001f - v[25];
  v[2] = 0.00106722f + v[2] + v[24] + 0.47045379944904037f * (v[32] * v[32] + v[29] * v[29]);
  v[7] = 0.00096166999999999997f + v[7] + v[24] + 0.47045379944904037f * (v[32] * v[32] + v[31] * v[31]) - v[2];
  v[24] = cosf(x[3]);
  v[33] = -1 * sinf(x[3]);
  v[34] = 0 - v[33];
  v[23] = 7.9699999999999999e-06f + v[15] * v[14] + v[4] * v[21] - 0.49616267741899167f * v[23] * v[18];
  v[19] = 8.5099999999999998e-06f + v[28] * v[13] + v[19] * v[14] + (-v[14]) * v[11] + v[21] * v[3] - 0.49616267741899167f * v[18] * v[20];
  v[11] = 8.1999999999999998e-07f + v[26] * v[23] + v[27] * (v[19] + v[19]) + (-v[27]) * v[19] - 0.47045379944904037f * v[29] * v[31];
  v[11] = v[11] + v[11];
  v[28] = (v[24] * v[7] + v[34] * v[11]) * v[24];
  v[11] = (v[33] * v[7] + v[24] * v[11]) * v[33];
  v[17] = -0.0014964288903239753f + 0.7668892308305405f * v[17];
  v[30] = 0.0023625104147315576f + 0.7668892308305405f * v[30];
  v[34] = -0.035000000000000003f + v[24] * v[17] + v[34] * v[30];
  v[3] = -0.015724485968499999f - v[34];
  v[21] = v[33] * v[17] + v[24] * v[30];
  v[20] = 0.061643973460099998f - v[21];
  v[18] = -1 * -1 * (1 - v[24]) + v[24];
  v[25] = 0.094f + v[18] * (0.012898355111129606f + 0.7668892308305405f * v[25]);
  v[14] = 0.077902800553000001f - v[25];
  v[13] = 0.0046090200000000001f + v[11] + v[2] + 1.1190850803981012f * (v[14] * v[14] + v[3] * v[3]);
  v[3] = 0.0068857299999999996f + v[5] - v[2] + v[7] - v[28] - v[11] + v[2] + 1.1190850803981012f * (v[3] * v[3] + v[20] * v[20]) - v[13];
  v[28] = 0.0067608399999999997f + v[28] + v[2] + 1.1190850803981012f * (v[14] * v[14] + v[20] * v[20]);
  v[2] = v[28] - v[13];
  v[11] = sinf(x[2]);
  v[7] = 0 - v[11];
  v[4] = cosf(x[2]);
  v[31] = -5.4000000000000002e-07f + v[6] * v[27] - v[9] - 0.47045379944904037f * v[32] * v[31];
  v[31] = 0.0011927299999999999f + (v[33] * (2.3960000000000001e-05f + v[23] * v[27] + (-v[26]) * v[19] - 0.47045379944904037f * v[32] * v[29]) + v[24] * 2.0f * v[31]) * v[18] - v[24] * v[31] - 1.1190850803981012f * v[14] * v[20];
  v[14] = v[7] * v[3] + v[4] * 2.0f * v[31];
  v[18] = v[14] * v[7];
  v[34] = 0.1191f + -0.0066867880755880566f + 0.57475315320428721f * v[34];
  v[20] = -0.013875959999999996f - v[34];
  v[25] = 0.033127920291718571f + 0.57475315320428721f * v[25];
  v[21] = 0.02621390533786614f + 0.57475315320428721f * v[21];
  v[7] = 0.21453992999999999f + v[7] * v[25] + v[4] * v[21];
  v[19] = 0.15087151124799994f - v[7];
  v[11] = -0.22099008000000001f + v[4] * v[25] + v[11] * v[21];
  v[23] = -0.26412471521399988f - v[11];
  v[33] = 0.010744719999999999f + v[18] + v[13] + 1.4699289942678153f * (v[23] * v[23] + v[20] * v[20]);
  v[24] = cosf(x[1]);
  v[11] = -0.08479392858317597f + 0.67896253663927664f * v[11];
  v[7] = 0.048435407264456734f + 0.67896253663927664f * v[7];
  v[0] = 0.024225859999999998f + v[24] * v[11] + v[0] * v[7];
  v[32] = -0.027326039999999999f - v[0];
  v[34] = -0.062f + (-1 * -1 * (1 - v[24]) + v[24]) * (-0.0044547030000948607f + 0.67896253663927664f * v[34]);
  v[29] = 0.0082979300000000002f - v[34];
  v[0] = -0.0076932367077192304f + 0.71846499867089308f * v[0];
  v[34] = 0.0023361577335788367f + 0.71846499867089308f * v[34];
  y[0] = 0.01056031f + (v[1] * (0.0099682399999999997f + v[3] + v[2] - v[2] - v[18] + v[13] + 1.4699289942678153f * (v[20] * v[20] + v[19] * v[19]) - v[33]) + v[24] * 2.0f * (0.0071000300000000002f + v[14] * v[4] - v[31] - 1.4699289942678153f * v[23] * v[19])) * v[1] + v[33] + 1.8985726700193815f * (v[32] * v[32] + v[29] * v[29]) + 9.3861872503409991f * (v[0] * v[0] + v[34] * v[34]);
  y[1] = -1 * (-1 * (0.016926259999999999f + v[2] + v[13] + 1.4699289942678153f * (v[23] * v[23] + v[19] * v[19])) + v[7] * -6.7436470103409993f * (0 - -1 * v[7]) - v[11] * -6.7436470103409993f * -1 * v[11]);
  y[2] = v[28] + 4.5786836803409994f * (v[25] * v[25] + v[21] * v[21]);
  y[3] = -1 * (-1 * v[5] + v[17] * -2.6316128828009999f * (0 - -1 * v[17]) - v[30] * -2.6316128828009999f * -1 * v[30]);
  y[4] = v[16] + 2.0181555795350001f * (v[22] * v[22] + v[10] * v[10]);
  y[5] = -1 * (-1 * v[12] + -0.00096305089820703383f - v[8] * -0.879060444725f * -1 * v[8]);
  y[6] = 0.0022466079104144208f;
}

uint8_t Inertia_Sched_Params_Valid(const Inertia_Sched_Params_TypeDef *p) {
  return (p != NULL && isfinite(p->J_Armature) && isfinite(p->J_Ref) &&
          isfinite(p->Alpha_Min) && isfinite(p->Alpha_Max) &&
          isfinite(p->Kp_Base) && isfinite(p->Ki_Base) &&
          isfinite(p->Kd_Base) && isfinite(p->Filter_Tau_S) &&
          p->J_Armature >= 0.0f && p->J_Ref > 0.0f &&
          p->Alpha_Min > 0.0f && p->Alpha_Max >= p->Alpha_Min &&
          p->Kp_Base >= 0.0f && p->Ki_Base >= 0.0f &&
          p->Kd_Base >= 0.0f && p->Filter_Tau_S >= 0.0f)
             ? 1U
             : 0U;
}

int Inertia_Sched_Eval_Arm_Diag(const float q[INERTIA_SCHED_NQ],
                                float m_diag[INERTIA_SCHED_NQ]) {
  if (m_diag == NULL)
    return -1;
  if (q == NULL) {
    memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
    return -1;
  }
  for (unsigned i = 0U; i < INERTIA_SCHED_NQ; ++i) {
    if (!isfinite(q[i])) {
      memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
      return -1;
    }
  }

  float out[INERTIA_SCHED_NQ];
  crba_diag_forward_zero(q, out);
  for (unsigned i = 0U; i < INERTIA_SCHED_NQ; ++i) {
    if (!isfinite(out[i]) || out[i] < 0.0f) {
      memset(m_diag, 0, sizeof(float) * INERTIA_SCHED_NQ);
      return -1;
    }
  }
  memcpy(m_diag, out, sizeof(float) * INERTIA_SCHED_NQ);
  return 0;
}

int Inertia_Sched_Init(const Inertia_Sched_Params_TypeDef *params,
                       Inertia_Sched_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
  if (state == NULL || Inertia_Sched_Params_Valid(params) == 0U)
    return -1;
  return 0;
}

void Inertia_Sched_Reset(Inertia_Sched_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
}

static int inertia_lpf_and_alpha(float j_eff, float j_ref, float alpha_min,
                                 float alpha_max, float filter_tau_s,
                                 float dt_s, uint8_t initialized,
                                 float prev_j_filtered, float *out_j_filt,
                                 float *out_alpha_raw, float *out_alpha) {
  if (!isfinite(j_eff))
    return -1;

  float j_filt;
  if (initialized == 0U || filter_tau_s == 0.0f) {
    j_filt = j_eff;
  } else {
    float k = dt_s / (filter_tau_s + dt_s);
    j_filt = prev_j_filtered + k * (j_eff - prev_j_filtered);
  }

  float alpha_raw = j_filt / j_ref;
  float alpha = fmaxf(alpha_min, fminf(alpha_max, alpha_raw));
  if (!isfinite(j_filt) || !isfinite(alpha_raw) || !isfinite(alpha))
    return -1;

  *out_j_filt = j_filt;
  *out_alpha_raw = alpha_raw;
  *out_alpha = alpha;
  return 0;
}

int Inertia_Sched_Update(const Inertia_Sched_Params_TypeDef *params,
                         Inertia_Sched_State_TypeDef *state, float j_link,
                         float dt_s) {
  if (state == NULL)
    return -1;
  if (Inertia_Sched_Params_Valid(params) == 0U || !isfinite(j_link) ||
      j_link < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f) {
    state->valid = 0U;
    return -1;
  }

  float j_eff = params->J_Armature + j_link;
  float j_filt = 0.0f;
  float alpha_raw = 0.0f;
  float alpha = 0.0f;
  if (inertia_lpf_and_alpha(j_eff, params->J_Ref, params->Alpha_Min,
                            params->Alpha_Max, params->Filter_Tau_S, dt_s,
                            state->initialized, state->j_filtered, &j_filt,
                            &alpha_raw, &alpha) != 0) {
    state->valid = 0U;
    return -1;
  }

  float kp = alpha * params->Kp_Base;
  float ki = alpha * params->Ki_Base;
  float kd = alpha * params->Kd_Base;
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd)) {
    state->valid = 0U;
    return -1;
  }

  state->j_link = j_link;
  state->j_eff = j_eff;
  state->j_filtered = j_filt;
  state->alpha_raw = alpha_raw;
  state->alpha = alpha;
  state->kp = kp;
  state->ki = ki;
  state->kd = kd;
  state->initialized = 1U;
  state->valid = 1U;
  return 0;
}

int Inertia_Sched_Apply_PID(const Inertia_Sched_State_TypeDef *state,
                            PID_Struct_TypeDef *speed_pid) {
  if (state == NULL || speed_pid == NULL || state->valid == 0U ||
      !isfinite(state->kp) || !isfinite(state->ki) || !isfinite(state->kd))
    return -1;

  speed_pid->Kp = state->kp;
  speed_pid->Ki = state->ki;
  speed_pid->Kd = state->kd;
  return 0;
}

float Inertia_Sched_Step_PID(const Inertia_Sched_Params_TypeDef *params,
                             Inertia_Sched_State_TypeDef *state,
                             PID_Struct_TypeDef *speed_pid, float j_link,
                             float dt_s, float target_rad_s,
                             float feedback_rad_s, uint8_t anti_windup) {
  if (speed_pid == NULL)
    return 0.0f;

  speed_pid->Anti_Windup = (anti_windup != 0U) ? 1U : 0U;
  if (Inertia_Sched_Update(params, state, j_link, dt_s) == 0)
    (void)Inertia_Sched_Apply_PID(state, speed_pid);
  PID_Position_Calculate_Dt(speed_pid, target_rad_s, feedback_rad_s, dt_s);
  return speed_pid->Output;
}

uint8_t Inertia_Sched_MIT_Params_Valid(
    const Inertia_Sched_MIT_Params_TypeDef *p) {
  return (p != NULL && isfinite(p->J_Armature) && isfinite(p->Model_Ratio) &&
          isfinite(p->J_Ref) && isfinite(p->Alpha_Min) &&
          isfinite(p->Alpha_Max) && isfinite(p->Wn_RadS) &&
          isfinite(p->Zeta) && isfinite(p->Kp_Mit_Max) &&
          isfinite(p->Kd_Mit_Max) && isfinite(p->Ki_Outer_Base) &&
          isfinite(p->Filter_Tau_S) && p->J_Armature >= 0.0f &&
          p->Model_Ratio > 0.0f && p->J_Ref > 0.0f && p->Alpha_Min > 0.0f &&
          p->Alpha_Max >= p->Alpha_Min && p->Wn_RadS >= 0.0f &&
          p->Zeta >= 0.0f && p->Kp_Mit_Max >= 0.0f &&
          p->Kp_Mit_Max <= INERTIA_SCHED_MIT_KP_PROTO_MAX &&
          p->Kd_Mit_Max >= 0.0f &&
          p->Kd_Mit_Max <= INERTIA_SCHED_MIT_KD_PROTO_MAX &&
          p->Ki_Outer_Base >= 0.0f && p->Filter_Tau_S >= 0.0f)
             ? 1U
             : 0U;
}

int Inertia_Sched_MIT_Init(const Inertia_Sched_MIT_Params_TypeDef *params,
                           Inertia_Sched_MIT_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
  if (state == NULL || Inertia_Sched_MIT_Params_Valid(params) == 0U)
    return -1;
  return 0;
}

void Inertia_Sched_MIT_Reset(Inertia_Sched_MIT_State_TypeDef *state) {
  if (state != NULL)
    memset(state, 0, sizeof(*state));
}

int Inertia_Sched_MIT_Update(const Inertia_Sched_MIT_Params_TypeDef *params,
                             Inertia_Sched_MIT_State_TypeDef *state,
                             float j_link, float dt_s) {
  if (state == NULL)
    return -1;
  if (Inertia_Sched_MIT_Params_Valid(params) == 0U || !isfinite(j_link) ||
      j_link < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f) {
    state->valid = 0U;
    return -1;
  }

  float r = params->Model_Ratio;
  float j_eff = params->J_Armature + r * r * j_link;
  float j_filt = 0.0f;
  float alpha_raw = 0.0f;
  float alpha = 0.0f;
  if (inertia_lpf_and_alpha(j_eff, params->J_Ref, params->Alpha_Min,
                            params->Alpha_Max, params->Filter_Tau_S, dt_s,
                            state->initialized, state->j_filtered, &j_filt,
                            &alpha_raw, &alpha) != 0) {
    state->valid = 0U;
    return -1;
  }

  float j_sched = alpha * params->J_Ref;
  float kp_req = j_sched * params->Wn_RadS * params->Wn_RadS;
  float kp_mit = fminf(kp_req, params->Kp_Mit_Max);
  float kd_req = 2.0f * params->Zeta * j_sched * params->Wn_RadS;
  float kd_mit = fminf(kd_req, params->Kd_Mit_Max);
  float kd_mcu = fmaxf(0.0f, kd_req - kd_mit);
  float ki_outer = alpha * params->Ki_Outer_Base;

  if (!isfinite(j_sched) || !isfinite(kp_req) || !isfinite(kp_mit) ||
      !isfinite(kd_req) || !isfinite(kd_mit) || !isfinite(kd_mcu) ||
      !isfinite(ki_outer)) {
    state->valid = 0U;
    return -1;
  }

  state->j_link = j_link;
  state->j_eff = j_eff;
  state->j_filtered = j_filt;
  state->j_sched = j_sched;
  state->alpha_raw = alpha_raw;
  state->alpha = alpha;
  state->kp_req = kp_req;
  state->kp_mit = kp_mit;
  state->kd_req = kd_req;
  state->kd_mit = kd_mit;
  state->kd_mcu = kd_mcu;
  state->ki_outer = ki_outer;
  state->kp_clamped = (kp_req > params->Kp_Mit_Max) ? 1U : 0U;
  state->initialized = 1U;
  state->valid = 1U;
  return 0;
}

int Inertia_Sched_MIT_Apply_SmoothI(
    const Inertia_Sched_MIT_State_TypeDef *state,
    PID_SmoothI_TypeDef *integral) {
  if (state == NULL || integral == NULL || state->valid == 0U ||
      !isfinite(state->ki_outer) || state->ki_outer < 0.0f)
    return -1;

  integral->Ki = state->ki_outer;
  if (integral->Ki <= 0.0f || !isfinite(integral->I_Max) ||
      integral->I_Max <= 0.0f || !isfinite(integral->E0) ||
      integral->E0 <= 0.0f) {
    integral->I_Output = 0.0f;
    integral->Enabled = 0U;
  } else {
    integral->Enabled = 1U;
  }
  return 0;
}

/* 示教与夹爪监督状态机，独立于 RTOS 和电机驱动。 */
#include "pbd_teach.h"
#include <math.h>

#define PBD_CLAP_SETTLE_SPEED 0.05f
#define PBD_CLAP_SETTLE_PTP_RAD 0.004f
#define PBD_CLAP_SETTLE_MS 120U
#define PBD_CLAP_NOISE_MS 10U
#define PBD_CLAP_TIMEOUT_MS 2500U
#define PBD_CLAP_LOST_MS 30U

/* 保护阈值必须留出非空抓取窗口，夹持时必须有正力矩上限。 */
static uint8_t config_valid(const pbd_teach_config_t *config) {
  return isfinite(config->clap_empty_guard_rad) &&
         isfinite(config->clap_confirm_min_rad) &&
         isfinite(config->clap_confirm_max_rad) &&
         isfinite(config->clap_torque_nm) && config->clap_torque_nm > 0.0f &&
         config->clap_confirm_max_rad <= config->clap_empty_guard_rad &&
         config->clap_confirm_min_rad < config->clap_confirm_max_rad;
}

/* 锁存故障，保留已有的夹爪命令，由调用者锁存臂体位置。 */
static void fault_hold(pbd_teach_t *teach, pbd_teach_error_t error) {
  teach->error = error;
  teach->mode = ARM_MODE_FAULT_HOLD;
}

/* 只在闭合命令生效后判稳，兼顾 120 ms 窗内位置峰峰值与速度；示教空抓允许单键复张重试。 */
static void check_closing(pbd_teach_t *teach, const pbd_teach_input_t *input) {
  const uint32_t now = input->now_ms;
  const uint8_t empty = input->clap_q >= teach->config.clap_empty_guard_rad;
  const uint8_t in_window = input->clap_q >= teach->config.clap_confirm_min_rad &&
                            input->clap_q <= teach->config.clap_confirm_max_rad;
  if (!empty && !in_window) {
    teach->settling = 0U;
    teach->noisy = 0U;
  } else {
    if (teach->settling != 0U) {
      if (input->clap_q < teach->settle_q_min)
        teach->settle_q_min = input->clap_q;
      if (input->clap_q > teach->settle_q_max)
        teach->settle_q_max = input->clap_q;
      if (teach->settle_q_max - teach->settle_q_min > PBD_CLAP_SETTLE_PTP_RAD) {
        /* 窗内角度位移超过 0.004 rad 说明仍在压缩/滑动，从当前角度重计判稳窗。 */
        teach->settle_start_ms = now;
        teach->settle_q_min = input->clap_q;
        teach->settle_q_max = input->clap_q;
        teach->noisy = 0U;
        if (fabsf(input->clap_v) > PBD_CLAP_SETTLE_SPEED)
          teach->settling = 0U;
      }
    }
    if (fabsf(input->clap_v) <= PBD_CLAP_SETTLE_SPEED) {
      if (teach->noisy != 0U && now - teach->noisy_start_ms >= PBD_CLAP_NOISE_MS)
        teach->settling = 0U;
      if (teach->settling == 0U) {
        teach->settle_start_ms = now;
        teach->settle_q_min = input->clap_q;
        teach->settle_q_max = input->clap_q;
        teach->settling = 1U;
      }
      teach->noisy = 0U;
      if (now - teach->settle_start_ms >= PBD_CLAP_SETTLE_MS) {
        if (empty) {
          teach->clap = PBD_CLAP_EMPTY;
          if (teach->mode == ARM_MODE_TEACH) {
            /* 示教态空抓仅置位夹爪单独报警，保持臂体示教浮游并允许单键复张重试。 */
            teach->error = PBD_ERR_GRASP_EMPTY;
          } else {
            fault_hold(teach, PBD_ERR_GRASP_EMPTY);
          }
        } else {
          teach->clap = PBD_CLAP_GRASP_HOLD;
        }
        return;
      }
    } else if (teach->noisy == 0U) {
      teach->noisy_start_ms = now;
      teach->noisy = 1U;
    } else if (now - teach->noisy_start_ms >= PBD_CLAP_NOISE_MS) {
      teach->settling = 0U;
    }
  }

  if (now - teach->close_start_ms >= PBD_CLAP_TIMEOUT_MS) {
    teach->clap = PBD_CLAP_FAULT;
    fault_hold(teach, PBD_ERR_GRASP_TIMEOUT);
  }
}

/* 已抓稳后，短暂角度毛刺不会触发脱落保护。 */
static void check_grip(pbd_teach_t *teach, const pbd_teach_input_t *input) {
  if (input->clap_q < teach->config.clap_empty_guard_rad) {
    teach->losing = 0U;
  } else if (teach->losing == 0U) {
    teach->lost_start_ms = input->now_ms;
    teach->losing = 1U;
  } else if (input->now_ms - teach->lost_start_ms >= PBD_CLAP_LOST_MS) {
    teach->clap = PBD_CLAP_EMPTY;
    fault_hold(teach, PBD_ERR_GRASP_LOST);
  }
}

/* 从 N 档重新使能后才允许接管，拨回 N 仅锁存臂体姿态，继续监督夹爪。 */
void Pbd_Teach_Step(pbd_teach_t *teach, const pbd_teach_config_t *config,
                    const pbd_teach_input_t *input) {
  if (input->enabled == 0U) {
    *teach = (pbd_teach_t){.episode_id = teach->episode_id};
    return;
  }
  if (teach->mode == ARM_MODE_IDLE) {
    if (input->neutral_mode != 0U)
      teach->mode = ARM_MODE_TELEOP;
    return;
  }
  if (teach->mode == ARM_MODE_FAULT_HOLD)
    return;
  if (teach->mode == ARM_MODE_HOMING || teach->mode == ARM_MODE_PLAYBACK)
    return;

  if ((teach->mode == ARM_MODE_TELEOP || teach->mode == ARM_MODE_HOLD) &&
      input->teach_requested != 0U && input->arm_healthy != 0U &&
      input->arm_still != 0U && input->clap_healthy != 0U && config_valid(config)) {
    teach->config = *config;
    teach->mode = ARM_MODE_TEACH;
    teach->clap = PBD_CLAP_OPEN;
    teach->error = PBD_ERR_NONE;
    teach->grip_requested = 0U;
    teach->settling = 0U;
    teach->noisy = 0U;
    teach->losing = 0U;
    ++teach->episode_id;
    return;
  }
  if (teach->mode == ARM_MODE_TELEOP)
    return;

  if (input->arm_healthy == 0U || input->clap_healthy == 0U) {
    fault_hold(teach, PBD_ERR_FEEDBACK);
    return;
  }
  if (teach->mode == ARM_MODE_TEACH && input->neutral_mode != 0U)
    teach->mode = ARM_MODE_HOLD;
  if (teach->mode == ARM_MODE_TEACH && input->toggle_clap != 0U) {
    teach->grip_requested ^= 1U;
    teach->clap = teach->grip_requested != 0U ? PBD_CLAP_CLOSING : PBD_CLAP_OPEN;
    teach->error = PBD_ERR_NONE;
    teach->close_start_ms = input->now_ms;
    teach->settling = 0U;
    teach->noisy = 0U;
    teach->losing = 0U;
  }
  if (teach->clap == PBD_CLAP_CLOSING)
    check_closing(teach, input);
  else if (teach->clap == PBD_CLAP_GRASP_HOLD)
    check_grip(teach, input);
}

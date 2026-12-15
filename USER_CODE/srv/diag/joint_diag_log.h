#ifndef JOINT_DIAG_LOG_H
#define JOINT_DIAG_LOG_H

#include "joint_calc.h"

enum {
#define JOINT_DIAG_CHANNEL(name, unit) JOINT_DIAG_##name,
#include "joint_diag_channels.def"
#undef JOINT_DIAG_CHANNEL
  JOINT_DIAG_CHANNELS
};
#define JOINT_DIAG_VERSION 5U
#define JOINT_DIAG_NUM_JOINTS 7U
#define JOINT_DIAG_CHANNELS_PER_JOINT 8U
#define JOINT_DIAG_FRAME_BYTES ((JOINT_DIAG_CHANNELS + 1U) * sizeof(float))

/* 全局状态位（编码至 global_flags，低 24 位保持 float32 整数精确性） */
#define JOINT_DIAG_GFLAG_ROBO_ENABLE (1U << 0U)
#define JOINT_DIAG_GFLAG_SETTING_ZERO (1U << 1U)
#define JOINT_DIAG_GFLAG_GRAVITY_FF_EN (1U << 2U)
#define JOINT_DIAG_GFLAG_HARNESS_FF_EN (1U << 3U)
#define JOINT_DIAG_GFLAG_USB_DROP (1U << 4U)
#define JOINT_DIAG_GFLAG_RNEA_VALID (1U << 5U)
#define JOINT_DIAG_GFLAG_J4_INERTIA_SCHED (1U << 6U)
#define JOINT_DIAG_GFLAG_DROP_SHIFT 8U
#define JOINT_DIAG_GFLAG_DROP_MASK 0xFFFFU

/* 单关节状态与限幅位（编码至 state_bits_<j>，低 24 位保持 float32 整数精确性） */
#define JOINT_DIAG_JSTATE_ENABLED (1U << 0U)
#define JOINT_DIAG_JSTATE_ONLINE (1U << 1U)
#define JOINT_DIAG_JSTATE_INITIALIZED (1U << 2U)
#define JOINT_DIAG_JSTATE_CONTROL_VALID (1U << 3U)
#define JOINT_DIAG_JSTATE_SUBMIT_VALID (1U << 4U)
#define JOINT_DIAG_JSTATE_SUBMIT_OK (1U << 5U)
#define JOINT_DIAG_JSTATE_TRAJ_EN (1U << 6U)
#define JOINT_DIAG_JSTATE_FRIC_EN (1U << 7U)
#define JOINT_DIAG_JSTATE_SAT_SPEED_PID (1U << 8U)
#define JOINT_DIAG_JSTATE_SAT_JOINT_OUT (1U << 9U)
#define JOINT_DIAG_JSTATE_SAT_DRIVER (1U << 10U)
#define JOINT_DIAG_JSTATE_SAT_INTEGRAL (1U << 11U)
#define JOINT_DIAG_JSTATE_SAT_TOTAL_CMD (1U << 12U)
#define JOINT_DIAG_JSTATE_TRAJ_OOR (1U << 13U)
#define JOINT_DIAG_JSTATE_MIT_ACTIVE (1U << 14U)
#define JOINT_DIAG_JSTATE_ERROR_SHIFT 16U
#define JOINT_DIAG_JSTATE_ERROR_MASK 0xFFU

/* PbD 状态字（编码至 pbd_state，低 24 位保持 float32 整数精确性） */
#define JOINT_DIAG_PBD_MODE_SHIFT 0U
#define JOINT_DIAG_PBD_MODE_MASK 0xFU
#define JOINT_DIAG_PBD_STEP_SHIFT 4U
#define JOINT_DIAG_PBD_STEP_MASK 0xFU
#define JOINT_DIAG_PBD_EPISODE_SHIFT 8U
#define JOINT_DIAG_PBD_EPISODE_MASK 0xFFU
#define JOINT_DIAG_PBD_CLAP_SHIFT 16U
#define JOINT_DIAG_PBD_CLAP_MASK 0xFU
#define JOINT_DIAG_PBD_TEACH_REC (1U << 20U)
#define JOINT_DIAG_PBD_LIMIT_WARN (1U << 21U)

typedef struct {
  uint32_t cycle;
  float command, driver_output;
  int status;
  uint8_t valid;
} joint_diag_submit_t;

/* 诊断数据流非阻塞输出回调：返回 0 表示已接收并开始发送，非 0 表示通道忙或未就绪 */
typedef uint8_t (*joint_diag_output_fn_t)(const uint8_t *data, uint16_t len,
                                          void *user_ctx);

typedef struct {
  uint64_t elapsed_cycles;
  uint32_t begin_cycle, last_cycle, frame, drop;
  float control_ms, dt_ms, time_s;
  joint_diag_submit_t submit[JOINT_DIAG_NUM_JOINTS]; /* 0..6: Yaw, Pitch1, Pitch2, J4, J5, J6, J7 */
  joint_diag_submit_t clap_submit;                   /* 夹爪轴 Clap 下发快照 */
  uint8_t clock_started, fill, pending, cycle_active;
  uint8_t buffers[2][JOINT_DIAG_FRAME_BYTES];
  joint_diag_output_fn_t output_fn;
  void *output_ctx;
} joint_diag_log_t;

typedef struct {
  const joint_t *joints[JOINT_DIAG_NUM_JOINTS]; /* 0..6: Yaw, Pitch1, Pitch2, J4, J5, J6, J7 */
  const joint_mit_t *mit_joints[JOINT_DIAG_NUM_JOINTS]; /* 已迁移为混合 MIT 的关节（非 NULL 优先采样） */
  const joint_t *clap;                          /* 夹爪关节 Clap（可选；NULL 时输出 NaN/0） */
  float ff_applied[JOINT_DIAG_NUM_JOINTS];      /* 各轴本拍输入前馈[N·m]（重力+线束） */
  uint32_t pbd_state;                           /* PbD 打包状态字，见 JOINT_DIAG_PBD_* */
  uint8_t robo_enabled, setting_zero;
  uint8_t gravity_enabled, harness_enabled;
  uint8_t rnea_valid, j4_inertia_sched_enabled;
} joint_diag_context_t;

/* 仅单个控制任务调用。Begin 在采样拍（500 Hz）启动记录；奇数 1 kHz 拍的 Submit
 * 照常执行 motor_set_value 但不覆盖采样快照；End 只在 Begin 激活拍尝试一次非阻塞发送。
 * 输出回调零拷贝使用双缓冲，在下次回调返回 0 前不重写该缓冲；忙时保留一帧并计数丢帧。 */
void Joint_Diag_Log_Set_Output(joint_diag_log_t *log,
                               joint_diag_output_fn_t output_fn,
                               void *user_ctx);
void Joint_Diag_Log_Begin(joint_diag_log_t *log);
/* 进入新示教 episode 时清零累计丢帧计数，避免开机空闲饱和误杀后续审计。 */
void Joint_Diag_Log_Reset_Drop(joint_diag_log_t *log);
int Joint_Diag_Log_Submit(joint_diag_log_t *log, uint8_t joint_index,
                          motor_device_t *dev, float command);
/* 通过 joint_submit_MIT() 下发混合 MIT 指令并记录本拍驱动回写与门控状态（v5 66 通道）。 */
int Joint_Diag_Log_Submit_MIT(joint_diag_log_t *log, uint8_t joint_index,
                              joint_mit_t *jm);
/* 下发夹爪轴 Clap 指令并记录本拍驱动回写与门控状态（v5 ch60..ch64）。 */
int Joint_Diag_Log_Submit_Clap(joint_diag_log_t *log, motor_device_t *dev,
                               float command);
void Joint_Diag_Log_End(joint_diag_log_t *log, const joint_diag_context_t *ctx,
                       uint8_t enabled);
#endif

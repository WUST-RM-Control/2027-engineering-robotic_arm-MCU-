/**
 * @file quintic_traj.h
 * @brief 7 轴分段五次 Hermite 多项式求值与静止到静止同步归位规划（纯 SI 算法）
 */

#ifndef __QUINTIC_TRAJ_H__
#define __QUINTIC_TRAJ_H__

#include <stdint.h>

#define QUINTIC_TRAJ_AXES 7U

/* 单轴归一化区间 tau in [0, 1] 上的五次幂基多项式 P(tau) = sum(c_k * tau^k) */
typedef struct {
  float c0;
  float c1;
  float c2;
  float c3;
  float c4;
  float c5;
} quintic_poly1d_t;

/* 7 轴共时间区间 [0, duration_s] 五次 Hermite 轨迹段 */
typedef struct {
  quintic_poly1d_t axes[QUINTIC_TRAJ_AXES];
  float duration_s;
  uint8_t valid;
} quintic_seg7_t;

/**
 * @brief 由起止边界条件 (q, v, a) 与名义段长 duration_s 预计算 7 轴五次多项式系数
 * @return 0 成功；-1 输入指针空、时长过小或含非有限数（同时置 valid = 0）
 */
int quintic_seg7_prepare(quintic_seg7_t *seg, const float q0[QUINTIC_TRAJ_AXES],
                         const float v0[QUINTIC_TRAJ_AXES],
                         const float a0[QUINTIC_TRAJ_AXES],
                         const float q1[QUINTIC_TRAJ_AXES],
                         const float v1[QUINTIC_TRAJ_AXES],
                         const float a1[QUINTIC_TRAJ_AXES], float duration_s);

/**
 * @brief 在名义局部时刻 t_local_s（范围 [0, duration_s]）按速度倍率 speed_scale 求值
 * @param speed_scale 时间缩放倍率，范围 (0, 1]；输出满足 v = scale * v_nom，a = scale^2 * a_nom
 * @return 0 成功；-1 段无效、倍率非法或输入含非有限数
 */
int quintic_seg7_eval(const quintic_seg7_t *seg, float t_local_s,
                      float speed_scale, float q[QUINTIC_TRAJ_AXES],
                      float v[QUINTIC_TRAJ_AXES], float a[QUINTIC_TRAJ_AXES]);

/**
 * @brief 计算 7 轴静止到静止同步五次归位曲线的最短安全时长 [s]
 * @note 对每轴取速度峰值 (15/8)*|dq|/v_max 与加速度峰值 sqrt((10/sqrt(3))*|dq|/a_max) 的最大值
 * @return 同步归位时长 [s]；参数非法返回 -1.0f
 */
float quintic_homing_duration(const float q0[QUINTIC_TRAJ_AXES],
                              const float q1[QUINTIC_TRAJ_AXES],
                              const float v_max[QUINTIC_TRAJ_AXES],
                              const float a_max[QUINTIC_TRAJ_AXES],
                              float min_duration_s);

#endif /* __QUINTIC_TRAJ_H__ */

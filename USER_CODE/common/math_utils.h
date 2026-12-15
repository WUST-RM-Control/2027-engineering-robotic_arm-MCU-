/**
 * @file    math_utils.h
 * @brief   通用纯数学工具、限幅/死区/斜坡与最小二乘拟合（零 HAL / 零 OS / 零堆分配）
 */
#ifndef __MATH_UTILS_H__
#define __MATH_UTILS_H__

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

#ifndef RADIAN_COEF
#define RADIAN_COEF 57.295779513f
#endif

#ifndef PI
#define PI 3.14159265354f
#endif

/* 物理单位换算常量（控制内部统一使用 SI 单位 rad、rad/s、s） */
#ifndef CONTROL_PI
#define CONTROL_PI 3.14159265358979323846f
#endif
#ifndef CONTROL_TWO_PI
#define CONTROL_TWO_PI (2.0f * CONTROL_PI)
#endif
#ifndef DEG_TO_RAD
#define DEG_TO_RAD (CONTROL_PI / 180.0f)
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG (180.0f / CONTROL_PI)
#endif
#ifndef RPM_TO_RAD_S
#define RPM_TO_RAD_S (CONTROL_TWO_PI / 60.0f)
#endif
#ifndef RAD_S_TO_RPM
#define RAD_S_TO_RPM (60.0f / CONTROL_TWO_PI)
#endif

#define VAL_LIMIT(val, min, max)                                               \
  do {                                                                         \
    if ((val) <= (min)) {                                                      \
      (val) = (min);                                                           \
    } else if ((val) >= (max)) {                                               \
      (val) = (max);                                                           \
    }                                                                          \
  } while (0)

#define ANGLE_LIMIT_360(val, angle)                                            \
  do {                                                                         \
    (val) = (angle) - (int)(angle);                                            \
    (val) += (int)(angle) % 360;                                               \
  } while (0)

#define ANGLE_LIMIT_360_TO_180(val)                                            \
  do {                                                                         \
    if ((val) > 180)                                                           \
      (val) -= 360;                                                            \
  } while (0)

#define VAL_MIN(a, b) ((a) < (b) ? (a) : (b))
#define VAL_MAX(a, b) ((a) > (b) ? (a) : (b))

/** 最小二乘静态窗口上限，避免 OLS_Init 使用堆内存 */
#define OLS_MAX_ORDER 16U

typedef struct {
  float input;        /* 输入数据 */
  float out;          /* 输出数据 */
  float min_value;    /* 限幅最小值 */
  float max_value;    /* 限幅最大值 */
  float frame_period; /* 时间间隔（秒） */
} ramp_function_source_t;

typedef struct {
  uint16_t Order;
  uint32_t Count;

  float *x;
  float *y;
  float x_buf[OLS_MAX_ORDER];
  float y_buf[OLS_MAX_ORDER];

  float k;
  float b;

  float StandardDeviation;

  float t[4];
} Ordinary_Least_Squares_t;

/*===| 原位限幅、死区与斜坡函数（合并自 Function.h） |===*/

void Limit_float(float *Input, float Up, float Down);
void Limit_int(int *Input, int Up, int Down);
void Ignor_float(float *Input, float Up, float Down);
void Deadline_Float(float *Input, float Up, float Down);
void Deadline_Zero_Float(float *Input, float DeadLine);
void Acc_Slow(float Target, float *Output, float Acc, float Dt);
float Caculate_Distence(float X, float Y);

/*===| 返回值型数学工具与斜波发生器（合并自 user_lib.h） |===*/

void ramp_init(ramp_function_source_t *ramp_source_type, float frame_period,
               float max, float min);
float ramp_calc(ramp_function_source_t *ramp_source_type, float input);

float abs_limit(float num, float Limit);
float sign(float value);
float float_deadband(float Value, float minValue, float maxValue);
int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue);
float float_constrain(float Value, float minValue, float maxValue);
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);
float loop_float_constrain(float Input, float minValue, float maxValue);
float theta_format(float Ang);
int float_rounding(float raw);

/* 弧度环绕归一化到 [-PI, PI] */
#define rad_format(Ang) loop_float_constrain((Ang), -PI, PI)

/*===| 最小二乘微分/平滑（静态缓冲，无动态内存分配） |===*/

void OLS_Init(Ordinary_Least_Squares_t *OLS, uint16_t order);
void OLS_Update(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float OLS_Derivative(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float OLS_Smooth(Ordinary_Least_Squares_t *OLS, float deltax, float y);
float Get_OLS_Derivative(Ordinary_Least_Squares_t *OLS);
float Get_OLS_Smooth(Ordinary_Least_Squares_t *OLS);

#ifdef __cplusplus
}
#endif

#endif /* __MATH_UTILS_H__ */

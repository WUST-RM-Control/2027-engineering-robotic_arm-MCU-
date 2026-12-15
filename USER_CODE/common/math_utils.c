/**
 * @file    math_utils.c
 * @brief   通用纯数学工具、限幅/死区/斜坡与最小二乘拟合实现（合并自 Function.c 与 user_lib.c）
 */
#include "math_utils.h"

#include <math.h>
#include <string.h>

/*===| 原位限幅、死区与斜坡函数 |===*/

/**
 * @brief 浮点限幅（若 Up < Down 则保持原值）
 */
void Limit_float(float *Input, float Up, float Down) {
  if (Up < Down) {
    return;
  }
  if (*Input > Up) {
    *Input = Up;
  } else if (*Input < Down) {
    *Input = Down;
  }
}

/**
 * @brief 整型限幅（若 Up < Down 则保持原值）
 */
void Limit_int(int *Input, int Up, int Down) {
  if (Up < Down) {
    return;
  }
  if (*Input > Up) {
    *Input = Up;
  } else if (*Input < Down) {
    *Input = Down;
  }
}

/**
 * @brief 区间内误差置零
 */
void Ignor_float(float *Input, float Up, float Down) {
  if (*Input < Up && *Input > Down) {
    *Input = 0.0f;
  }
}

/**
 * @brief 死区置零（若 Up < Down 则保持原值）
 */
void Deadline_Float(float *Input, float Up, float Down) {
  if (Up < Down) {
    return;
  }
  if (*Input < Up && *Input > Down) {
    *Input = 0.0f;
  }
}

/**
 * @brief 死区外从零开始的线性重映射（使用单精度 fabsf 走硬件 FPU）
 */
void Deadline_Zero_Float(float *Input, float DeadLine) {
  if (fabsf(*Input) < DeadLine) {
    *Input = 0.0f;
  } else {
    if (*Input > 0.0f) {
      *Input = (*Input - DeadLine) / (1.0f - DeadLine);
    } else if (*Input < 0.0f) {
      *Input = (*Input + DeadLine) / (1.0f - DeadLine);
    }
  }
}

/**
 * @brief 输出限速斜坡逼近目标值
 */
void Acc_Slow(float Target, float *Output, float Acc, float Dt) {
  if (Target > *Output + Dt * Acc) {
    *Output += Dt * Acc;
  } else if (Target < *Output - Dt * Acc) {
    *Output -= Dt * Acc;
  } else {
    *Output = Target;
  }
}

/**
 * @brief 计算二维欧氏距离（使用硬件单精度 sqrtf）
 */
float Caculate_Distence(float X, float Y) { return sqrtf(X * X + Y * Y); }

/*===| 斜波函数与返回值型数学工具 |===*/

/**
 * @brief 斜波发生器初始化
 */
void ramp_init(ramp_function_source_t *ramp_source_type, float frame_period,
               float max, float min) {
  ramp_source_type->frame_period = frame_period;
  ramp_source_type->max_value = max;
  ramp_source_type->min_value = min;
  ramp_source_type->input = 0.0f;
  ramp_source_type->out = 0.0f;
}

/**
 * @brief 斜波发生器单步积分计算
 */
float ramp_calc(ramp_function_source_t *ramp_source_type, float input) {
  ramp_source_type->input = input;
  ramp_source_type->out +=
      ramp_source_type->input * ramp_source_type->frame_period;
  if (ramp_source_type->out > ramp_source_type->max_value) {
    ramp_source_type->out = ramp_source_type->max_value;
  } else if (ramp_source_type->out < ramp_source_type->min_value) {
    ramp_source_type->out = ramp_source_type->min_value;
  }
  return ramp_source_type->out;
}

/**
 * @brief 对称绝对值限幅
 */
float abs_limit(float num, float Limit) {
  if (num > Limit) {
    num = Limit;
  } else if (num < -Limit) {
    num = -Limit;
  }
  return num;
}

/**
 * @brief 返回符号（非负返回 1.0f，负数返回 -1.0f）
 */
float sign(float value) { return (value >= 0.0f) ? 1.0f : -1.0f; }

/**
 * @brief 浮点死区
 */
float float_deadband(float Value, float minValue, float maxValue) {
  if (Value < maxValue && Value > minValue) {
    Value = 0.0f;
  }
  return Value;
}

/**
 * @brief int16 死区
 */
int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue) {
  if (Value < maxValue && Value > minValue) {
    Value = 0;
  }
  return Value;
}

/**
 * @brief 浮点上下限幅
 */
float float_constrain(float Value, float minValue, float maxValue) {
  if (Value < minValue) {
    return minValue;
  }
  if (Value > maxValue) {
    return maxValue;
  }
  return Value;
}

/**
 * @brief int16 上下限幅
 */
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue) {
  if (Value < minValue) {
    return minValue;
  }
  if (Value > maxValue) {
    return maxValue;
  }
  return Value;
}

/**
 * @brief 循环区间限幅（如角度环绕）
 */
float loop_float_constrain(float Input, float minValue, float maxValue) {
  if (maxValue <= minValue) {
    return Input;
  }

  float len = maxValue - minValue;
  if (Input > maxValue) {
    while (Input > maxValue) {
      Input -= len;
    }
  } else if (Input < minValue) {
    while (Input < minValue) {
      Input += len;
    }
  }
  return Input;
}

/**
 * @brief 角度归一化到 [-180, 180] 度
 */
float theta_format(float Ang) {
  return loop_float_constrain(Ang, -180.0f, 180.0f);
}

/**
 * @brief 浮点四舍五入取整（修正原 static 变量非可重入隐患）
 */
int float_rounding(float raw) {
  int integer = (int)raw;
  float decimal = raw - (float)integer;
  if (decimal > 0.5f) {
    integer++;
  }
  return integer;
}

/*===| 最小二乘微分与平滑 |===*/

/**
 * @brief 最小二乘法初始化（使用结构体内置静态缓冲，无堆分配）
 */
void OLS_Init(Ordinary_Least_Squares_t *OLS, uint16_t order) {
  if (OLS == NULL) {
    return;
  }
  if (order > OLS_MAX_ORDER) {
    order = OLS_MAX_ORDER;
  }

  OLS->Order = order;
  OLS->Count = 0U;
  OLS->x = OLS->x_buf;
  OLS->y = OLS->y_buf;
  OLS->k = 0.0f;
  OLS->b = 0.0f;
  OLS->StandardDeviation = 0.0f;
  memset(OLS->x_buf, 0, sizeof(OLS->x_buf));
  memset(OLS->y_buf, 0, sizeof(OLS->y_buf));
  memset(OLS->t, 0, sizeof(OLS->t));
}

/**
 * @brief 最小二乘法更新（拟合斜率 k 与截距 b）
 */
void OLS_Update(Ordinary_Least_Squares_t *OLS, float deltax, float y) {
  if (OLS == NULL || OLS->Order < 2U || OLS->x == NULL || OLS->y == NULL) {
    return;
  }

  float temp = OLS->x[1];
  for (uint16_t i = 0U; i < OLS->Order - 1U; ++i) {
    OLS->x[i] = OLS->x[i + 1U] - temp;
    OLS->y[i] = OLS->y[i + 1U];
  }
  OLS->x[OLS->Order - 1U] = OLS->x[OLS->Order - 2U] + deltax;
  OLS->y[OLS->Order - 1U] = y;

  if (OLS->Count < OLS->Order) {
    OLS->Count++;
  }
  memset(OLS->t, 0, sizeof(OLS->t));
  for (uint16_t i = (uint16_t)(OLS->Order - OLS->Count); i < OLS->Order; ++i) {
    OLS->t[0] += OLS->x[i] * OLS->x[i];
    OLS->t[1] += OLS->x[i];
    OLS->t[2] += OLS->x[i] * OLS->y[i];
    OLS->t[3] += OLS->y[i];
  }

  float denom = OLS->t[0] * (float)OLS->Order - OLS->t[1] * OLS->t[1];
  if (fabsf(denom) > 1e-12f) {
    OLS->k = (OLS->t[2] * (float)OLS->Order - OLS->t[1] * OLS->t[3]) / denom;
    OLS->b = (OLS->t[0] * OLS->t[3] - OLS->t[1] * OLS->t[2]) / denom;
  }

  OLS->StandardDeviation = 0.0f;
  for (uint16_t i = (uint16_t)(OLS->Order - OLS->Count); i < OLS->Order; ++i) {
    OLS->StandardDeviation += fabsf(OLS->k * OLS->x[i] + OLS->b - OLS->y[i]);
  }
  OLS->StandardDeviation /= (float)OLS->Order;
}

/**
 * @brief 最小二乘法提取信号微分
 */
float OLS_Derivative(Ordinary_Least_Squares_t *OLS, float deltax, float y) {
  if (OLS == NULL || OLS->Order < 2U || OLS->x == NULL || OLS->y == NULL) {
    return 0.0f;
  }

  float temp = OLS->x[1];
  for (uint16_t i = 0U; i < OLS->Order - 1U; ++i) {
    OLS->x[i] = OLS->x[i + 1U] - temp;
    OLS->y[i] = OLS->y[i + 1U];
  }
  OLS->x[OLS->Order - 1U] = OLS->x[OLS->Order - 2U] + deltax;
  OLS->y[OLS->Order - 1U] = y;

  if (OLS->Count < OLS->Order) {
    OLS->Count++;
  }

  memset(OLS->t, 0, sizeof(OLS->t));
  for (uint16_t i = (uint16_t)(OLS->Order - OLS->Count); i < OLS->Order; ++i) {
    OLS->t[0] += OLS->x[i] * OLS->x[i];
    OLS->t[1] += OLS->x[i];
    OLS->t[2] += OLS->x[i] * OLS->y[i];
    OLS->t[3] += OLS->y[i];
  }

  float denom = OLS->t[0] * (float)OLS->Order - OLS->t[1] * OLS->t[1];
  if (fabsf(denom) > 1e-12f) {
    OLS->k = (OLS->t[2] * (float)OLS->Order - OLS->t[1] * OLS->t[3]) / denom;
  }

  OLS->StandardDeviation = 0.0f;
  for (uint16_t i = (uint16_t)(OLS->Order - OLS->Count); i < OLS->Order; ++i) {
    OLS->StandardDeviation += fabsf(OLS->k * OLS->x[i] + OLS->b - OLS->y[i]);
  }
  OLS->StandardDeviation /= (float)OLS->Order;

  return OLS->k;
}

/**
 * @brief 获取最近一次最小二乘微分值
 */
float Get_OLS_Derivative(Ordinary_Least_Squares_t *OLS) {
  return (OLS != NULL) ? OLS->k : 0.0f;
}

/**
 * @brief 最小二乘法平滑信号
 */
float OLS_Smooth(Ordinary_Least_Squares_t *OLS, float deltax, float y) {
  if (OLS == NULL || OLS->Order < 2U || OLS->x == NULL || OLS->y == NULL) {
    return y;
  }
  OLS_Update(OLS, deltax, y);
  return OLS->k * OLS->x[OLS->Order - 1U] + OLS->b;
}

/**
 * @brief 获取最近一次最小二乘平滑输出
 */
float Get_OLS_Smooth(Ordinary_Least_Squares_t *OLS) {
  if (OLS == NULL || OLS->Order == 0U || OLS->x == NULL) {
    return 0.0f;
  }
  return OLS->k * OLS->x[OLS->Order - 1U] + OLS->b;
}

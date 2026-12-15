//=====================================================================================
//                    PID[PID计算]
// PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max)
// PID_Position_Calculate(PID_Struct_TypeDef *PID_Struct, float Target, float Feedback)
//=====================================================================================

#include "PID.h"
#include <math.h>
#include <string.h>

/**
 * @brief PID前馈位置式计算（显式传入步长 dt_s，零硬件依赖）
 *
 * @param PID_Struct PID数据结构体
 * @param Target     目标值
 * @param Feedback   反馈值
 * @param dt_s       控制周期（秒）
 */
void PID_Position_Calculate_Dt(PID_Struct_TypeDef *PID_Struct, float Target,
                               float Feedback, float dt_s)
{
    /*===| 赋值+输入低通滤波 |===*/
    PID_Struct->Target = PID_Struct->Targer_LowPass_K * Target + (1 - PID_Struct->Targer_LowPass_K) * PID_Struct->Target_Last;
    PID_Struct->Feedback = Feedback;

	/*===| 计算误差 |===*/
	PID_Struct->Error = PID_Struct->Target - PID_Struct->Feedback;

    PID_Struct->Dt = (isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;
    /* 积分和微分均以秒为时间基准。 */
    /*===| 计算各部分输出 |===*/
    PID_Struct->K_Output =  PID_Struct->Kp * PID_Struct->Error;
    PID_Struct->D_Output = PID_Struct->Dt > 0.0f
        ? PID_Struct->Kd * (PID_Struct->Error - PID_Struct->Error_Last) / PID_Struct->Dt
        : 0.0f;
    PID_Struct->F_Output =  PID_Struct->Kf * PID_Struct->Target;

    float next_i = PID_Struct->I_Output + PID_Struct->Ki * PID_Struct->Error * PID_Struct->Dt;

	/*===| 积分输出限幅 |===*/
	if(next_i >  PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	next_i =  PID_Struct->I_Output_Max;
	if(next_i < -PID_Struct->I_Output_Max && PID_Struct->I_Output_Max != 0)	next_i = -PID_Struct->I_Output_Max;

    /* 条件积分抗饱和：总输出已在同方向饱和时停止积分累积，误差反向时允许退饱和 */
    if (PID_Struct->Anti_Windup != 0U && PID_Struct->Output_Max >= 0.0f) {
      float raw_with_next_i = PID_Struct->K_Output + next_i + PID_Struct->D_Output + PID_Struct->F_Output;
      float delta_i = next_i - PID_Struct->I_Output;
      if ((raw_with_next_i > PID_Struct->Output_Max && delta_i > 0.0f) ||
          (raw_with_next_i < -PID_Struct->Output_Max && delta_i < 0.0f)) {
        next_i = PID_Struct->I_Output;
      }
    }
    PID_Struct->I_Output = next_i;

	/*===| 计算总输出 |===*/
	PID_Struct->Output = PID_Struct->K_Output + PID_Struct->I_Output + PID_Struct->D_Output + PID_Struct->F_Output;
    
	
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max) PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max) PID_Struct->Output = -PID_Struct->Output_Max;
	
    /*===| 记录误差和输出 |===*/
	PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Target_Last = PID_Struct->Target;
}

/**
 * @brief PID增量式计算（显式传入步长 dt_s，零硬件依赖）
 *
 * @param PID_Struct PID数据结构体
 * @param Target     目标值
 * @param Feedback   反馈值
 * @param dt_s       控制周期（秒）
 */
void PID_Incress_Calculate_Dt(PID_Struct_TypeDef *PID_Struct, float Target,
                              float Feedback, float dt_s)
{
	/*===| 计算误差 |===*/
    PID_Struct->Error_Last_Last = PID_Struct->Error_Last;
    PID_Struct->Error_Last = PID_Struct->Error;
	PID_Struct->Error = Target - Feedback;

    /*===| 计算各部分输出 |===*/
    PID_Struct->Dt = (isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;
    float derivative = PID_Struct->Dt > 0.0f ? (PID_Struct->Error - PID_Struct->Error_Last) / PID_Struct->Dt : 0.0f;
    PID_Struct->Output += PID_Struct->Kp * (PID_Struct->Error - PID_Struct->Error_Last)
                        + PID_Struct->Ki * PID_Struct->Error * PID_Struct->Dt
                        + PID_Struct->Kd * (derivative - PID_Struct->Derivative_Last);
    PID_Struct->Derivative_Last = derivative;
    
    /*===| 输出限幅 |===*/
	if(PID_Struct->Output >  PID_Struct->Output_Max)	PID_Struct->Output =  PID_Struct->Output_Max;
	if(PID_Struct->Output < -PID_Struct->Output_Max)	PID_Struct->Output = -PID_Struct->Output_Max;
}

/**
 * @brief PID参数初始化
 *
 * @param PID结构体
 * @param Kp, Ki, Kd, Kf, I_Output_Max, Output_Max
 */
void PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max)
{
    PID_Struct->Kp = Kp;
    PID_Struct->Ki = Ki;
    PID_Struct->Kd = Kd;
    PID_Struct->Kf = Kf;
    PID_Struct->I_Output_Max = I_Output_Max;
    PID_Struct->Output_Max = Output_Max;
    PID_Struct->Targer_LowPass_K = 1;
    PID_Struct->Anti_Windup = 0U;
}

void PID_Set_AntiWindup(PID_Struct_TypeDef *PID_Struct, uint8_t enabled)
{
    if (PID_Struct != NULL)
        PID_Struct->Anti_Windup = (enabled != 0U) ? 1U : 0U;
}

int PID_SmoothI_Init(PID_SmoothI_TypeDef *pid, float ki, float e0, float i_max)
{
    if (pid == NULL)
        return -1;
    memset(pid, 0, sizeof(*pid));

    if (!isfinite(ki) || !isfinite(e0) || !isfinite(i_max) ||
        ki < 0.0f || e0 <= 0.0f || i_max < 0.0f)
        return -1;

    pid->Ki = ki;
    pid->E0 = e0;
    pid->I_Max = i_max;
    pid->Enabled = (ki > 0.0f && i_max > 0.0f) ? 1U : 0U;
    return 0;
}

void PID_SmoothI_Reset(PID_SmoothI_TypeDef *pid)
{
    if (pid == NULL)
        return;
    pid->Error = 0.0f;
    pid->Phi_Error = 0.0f;
    pid->I_Output = 0.0f;
    pid->Dt = 0.0f;
}

float PID_SmoothI_Step(PID_SmoothI_TypeDef *pid, float error, float dt_s,
                       float tau_other, float tau_total_max)
{
    if (pid == NULL)
        return 0.0f;

    /* I_Max <= 0、Ki <= 0 或 E0 <= 0 时显式归零，避免沿用旧版 I_Output_Max != 0 的静默放行 */
    if (!isfinite(pid->Ki) || !isfinite(pid->E0) || !isfinite(pid->I_Max) ||
        pid->Ki <= 0.0f || pid->E0 <= 0.0f || pid->I_Max <= 0.0f) {
        pid->Error = 0.0f;
        pid->Phi_Error = 0.0f;
        pid->I_Output = 0.0f;
        pid->Dt = 0.0f;
        pid->Enabled = 0U;
        return 0.0f;
    }
    pid->Enabled = 1U;

    float curr_i = isfinite(pid->I_Output)
                       ? fmaxf(-pid->I_Max, fminf(pid->I_Max, pid->I_Output))
                       : 0.0f;
    if (!isfinite(error) || !isfinite(dt_s) || dt_s <= 0.0f ||
        !isfinite(tau_other) || !isfinite(tau_total_max) || tau_total_max < 0.0f) {
        pid->I_Output = curr_i;
        pid->Phi_Error = 0.0f;
        pid->Dt = 0.0f;
        return curr_i;
    }

    float ratio = error / pid->E0;
    float denom = 1.0f + ratio * ratio;
    float phi = isfinite(denom) ? (error / denom) : 0.0f;

    float next_i = curr_i + pid->Ki * phi * dt_s;
    if (!isfinite(next_i))
        next_i = curr_i;
    next_i = fmaxf(-pid->I_Max, fminf(pid->I_Max, next_i));

    /* 基于预期总力矩的条件抗饱和：系统总输出已在误差方向饱和时冻结积分，误差反向允许退饱和 */
    float delta_i = next_i - curr_i;
    float tau_total_raw = tau_other + next_i;
    if (!isfinite(tau_total_raw) ||
        (tau_total_raw > tau_total_max && delta_i > 0.0f) ||
        (tau_total_raw < -tau_total_max && delta_i < 0.0f)) {
        next_i = curr_i;
    }

    pid->Error = error;
    pid->Phi_Error = phi;
    pid->Dt = dt_s;
    pid->I_Output = next_i;
    return next_i;
}

float PID_SmoothI_Bleed(PID_SmoothI_TypeDef *pid, float dt_s, float tau_bleed_s)
{
    if (pid == NULL)
        return 0.0f;
    if (!isfinite(pid->I_Output)) {
        pid->I_Output = 0.0f;
        return 0.0f;
    }
    if (!isfinite(dt_s) || dt_s <= 0.0f)
        return pid->I_Output;
    if (!isfinite(tau_bleed_s) || tau_bleed_s <= 0.0f) {
        pid->I_Output = 0.0f;
        pid->Error = 0.0f;
        pid->Phi_Error = 0.0f;
        pid->Dt = dt_s;
        return 0.0f;
    }

    float expo = -fminf(dt_s / tau_bleed_s, 80.0f);
    float decayed = pid->I_Output * expf(expo);
    if (!isfinite(decayed) || fabsf(decayed) < 1e-12f)
        decayed = 0.0f;
    pid->I_Output = decayed;
    pid->Dt = dt_s;
    return decayed;
}


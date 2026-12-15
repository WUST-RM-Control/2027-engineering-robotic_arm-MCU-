#ifndef __PID__
#define __PID__

#include <stddef.h>
#include <stdint.h>


/*===| PID结构体定义 |===*/
typedef struct
{
    uint32_t DWT_Count;
    float Dt; // s
    float Derivative_Last; // 增量式 PID 上一拍误差导数
    
    float Kp;
    float Ki; // 输出/(误差*s)
    float Kd; // 输出*s/误差
    float Kf;
    
    float Target;
    float Target_Last;
    float Feedback;
    float Targer_LowPass_K;
    
    float Error;
    float Error_Last;   
    float Error_Last_Last;     
    
    float K_Output;
    float I_Output;
    float D_Output;
    float F_Output;
    
    float Output;
    
    float I_Output_Max;
    float Output_Max;
    uint8_t Anti_Windup;
} PID_Struct_TypeDef;

void PID_Init(PID_Struct_TypeDef *PID_Struct, float Kp, float Ki, float Kd, float Kf, float I_Output_Max, float Output_Max);
void PID_Set_AntiWindup(PID_Struct_TypeDef *PID_Struct, uint8_t enabled);

/* 显式传入 dt_s 的纯净计算入口（common 层不依赖 DWT 硬件定时器） */
void PID_Position_Calculate_Dt(PID_Struct_TypeDef *PID_Struct, float Target,
                               float Feedback, float dt_s);
void PID_Incress_Calculate_Dt(PID_Struct_TypeDef *PID_Struct, float Target,
                              float Feedback, float dt_s);

/* 连续光滑非线性有界积分器（Kelly 有界误差积分，供混合 MIT 外环慢速消静差）：
 *   phi(e) = e / (1 + (e / E0)^2)
 *   next_i = clamp(I_Output + Ki * phi(e) * dt_s, -I_Max, I_Max)
 * 条件抗饱和直接校验预期总力矩 tau_other + next_i 与 ±tau_total_max。 */
typedef struct {
  float Ki;        /* 积分增益 [N·m/(rad·s)]，>= 0 */
  float E0;        /* 光滑饱和误差尺度 [rad]，> 0 */
  float I_Max;     /* 积分项单独力矩限幅 [N·m]，>= 0 (<=0 或 Ki<=0 时清零归位) */
  float Error;     /* 最近一次输入位置误差 [rad] */
  float Phi_Error; /* 最近一次非线性饱和误差 phi(e) [rad] */
  float I_Output;  /* 当前积分力矩状态 [N·m] */
  float Dt;        /* 最近一次显式传入步长 [s] */
  uint8_t Enabled; /* 1 = 参数合法且处于激活态 (Ki>0 && I_Max>0 && E0>0) */
} PID_SmoothI_TypeDef;

/* 初始化平滑积分器。ki/i_max 允许为 0（合法禁用状态，Enabled=0）；
 * 若出现非有限值、负值或 e0 <= 0，清零结构体并返回 -1。 */
int PID_SmoothI_Init(PID_SmoothI_TypeDef *pid, float ki, float e0, float i_max);

/* 显式传入 dt_s、其余前馈/PD 总和 tau_other 与系统总力矩上限 tau_total_max。
 * 当 I_Max <= 0 || Ki <= 0 || E0 <= 0 时显式清零 I_Output 并返回 0。 */
float PID_SmoothI_Step(PID_SmoothI_TypeDef *pid, float error, float dt_s,
                       float tau_other, float tau_total_max);

/* 指数泄放 I_Output <- I_Output * exp(-dt_s / tau_bleed_s)，供柔顺/失能无扰切换；
 * tau_bleed_s <= 0 时立即归零。 */
float PID_SmoothI_Bleed(PID_SmoothI_TypeDef *pid, float dt_s, float tau_bleed_s);

/* 清零积分输出与历史观测量（保留配置参数 Ki/E0/I_Max/Enabled）。 */
void PID_SmoothI_Reset(PID_SmoothI_TypeDef *pid);

#endif

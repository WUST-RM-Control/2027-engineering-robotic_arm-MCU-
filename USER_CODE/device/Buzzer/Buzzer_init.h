#ifndef __Buzzer_Task__
#define __Buzzer_Task__

#include "main.h"

//蜂鸣器音效任务间隔，10ms。建议不要高于30。
#define BUZZER_TASK_CONTROL_TIME 10

/*===| 预设音效枚举定义 |===*/
typedef enum {
  Buzzer_SoundEffect_OFF = 0,
  Buzzer_SoundEffect_SystemStart,
  Buzzer_SoundEffect_SuperCap_ON,
  Buzzer_SoundEffect_SuperCap_OFF,
  Buzzer_SoundEffect_Aim_ON,
  Buzzer_SoundEffect_Aim_OFF,
  Buzzer_SoundEffect_Speed1,
  Buzzer_SoundEffect_Speed2,
  Buzzer_SoundEffect_Speed3,
  Buzzer_SoundEffect_Speed4,
  Buzzer_SoundEffect_Speed5,
  Buzzer_SoundEffect_Shoot1,
  Buzzer_SoundEffect_Shoot2,
  Buzzer_SoundEffect_Shoot3,
  Buzzer_SoundEffect_Shoot4,
  Buzzer_SoundEffect_Shoot5,
  Buzzer_SoundEffect_Shoot6,
  Buzzer_SoundEffect_Shoot7,
  Buzzer_SoundEffect_Shoot8,
} Buzzer_SoundEffect_EnumTypedef;

/*===| 蜂鸣器音调枚举定义 |===*/
typedef enum {
  P = 0,
  L1,
  L2,
  L3,
  L4,
  L5,
  L6,
  L7,
  M1,
  M2,
  M3,
  M4,
  M5,
  M6,
  M7,
  H1,
  H2,
  H3,
  H4,
  H5,
  H6,
  H7,
} Buzzer_Tone_EnumTypedef;

/**
 * @brief 绑定蜂鸣器硬件定时器与时钟频率（必须在 Buzzer_Init 之前调用；未调用时默认 htim12 / CH2 / 275 MHz）
 */
void Buzzer_BindTimer(TIM_HandleTypeDef *htim, uint32_t channel,
                      uint32_t tim_clk_hz);

void Buzzer_Init(void);

void Buzzer_Set_SoundEffect(Buzzer_SoundEffect_EnumTypedef SoundEffect);

/**
 * @brief 消费一次 Buzzer_Set_SoundEffect 触发标记（供 Buzzer_Task 识别同音效重播）
 * @return 1 = 自上次读取以来有新的音效下发请求；0 = 无新请求
 */
uint8_t Buzzer_TakeRetrigger(void);

void Buzzer_Set_Tone(Buzzer_Tone_EnumTypedef Tone);

void Buzzer_Start(void);

void Buzzer_Stop(void);

extern volatile Buzzer_SoundEffect_EnumTypedef Buzzer_SoundEffect;

#endif

#include "Buzzer_init.h"
#include "tim.h"

/* 默认板级定时器与时钟（未调用 Buzzer_BindTimer 时兜底） */
#define BUZZER_DEFAULT_TIM_CLK_HZ 275000000UL

static TIM_HandleTypeDef *s_buzzer_tim = &htim12;
static uint32_t s_buzzer_channel = TIM_CHANNEL_2;
static uint32_t s_buzzer_tim_clk_hz = BUZZER_DEFAULT_TIM_CLK_HZ;
static volatile uint8_t s_buzzer_retrigger = 0U;

/* 跨任务读写：Buzzer_Task 状态机消费此变量，其它任务用 Buzzer_Set_SoundEffect() 写入 */
volatile Buzzer_SoundEffect_EnumTypedef Buzzer_SoundEffect;

void Buzzer_BindTimer(TIM_HandleTypeDef *htim, uint32_t channel,
                      uint32_t tim_clk_hz) {
  if (htim != NULL) {
    s_buzzer_tim = htim;
    s_buzzer_channel = channel;
  }
  if (tim_clk_hz > 0UL) {
    s_buzzer_tim_clk_hz = tim_clk_hz;
  }
}

void Buzzer_Init(void) {
  /*===| 启动蜂鸣器PWM |===*/
  if (s_buzzer_tim == NULL) {
    return;
  }
  HAL_TIM_Base_Start(s_buzzer_tim);
  HAL_TIM_PWM_Start(s_buzzer_tim, s_buzzer_channel);
}

void Buzzer_Start(void) {
  if (s_buzzer_tim != NULL) {
    HAL_TIM_PWM_Start(s_buzzer_tim, s_buzzer_channel);
  }
}

void Buzzer_Stop(void) {
  if (s_buzzer_tim != NULL) {
    HAL_TIM_PWM_Stop(s_buzzer_tim, s_buzzer_channel);
  }
}

/**
 * @brief 设置蜂鸣器音效
 */
void Buzzer_Set_SoundEffect(Buzzer_SoundEffect_EnumTypedef SoundEffect) {
  Buzzer_SoundEffect = SoundEffect;
  s_buzzer_retrigger = 1U;
}

uint8_t Buzzer_TakeRetrigger(void) {
  uint8_t pending = s_buzzer_retrigger;
  if (pending != 0U) {
    s_buzzer_retrigger = 0U;
  }
  return pending;
}

/**
 * @brief 设置蜂鸣器音调
 */
void Buzzer_Set_Tone(Buzzer_Tone_EnumTypedef Tone) {
  uint16_t PSC = 50;
  uint32_t ARL = 100;
  const uint32_t clk_hz = s_buzzer_tim_clk_hz;

  if (s_buzzer_tim == NULL) {
    return;
  }

  switch ((uint8_t)Tone) {
  case P:
    PSC = 50;
    ARL = 100;
    break;
  case L1:
    PSC = 50;
    ARL = clk_hz / PSC / 262U;
    break;
  case L2:
    PSC = 50;
    ARL = clk_hz / PSC / 294U;
    break;
  case L3:
    PSC = 50;
    ARL = clk_hz / PSC / 330U;
    break;
  case L4:
    PSC = 50;
    ARL = clk_hz / PSC / 349U;
    break;
  case L5:
    PSC = 50;
    ARL = clk_hz / PSC / 392U;
    break;
  case L6:
    PSC = 50;
    ARL = clk_hz / PSC / 440U;
    break;
  case L7:
    PSC = 50;
    ARL = clk_hz / PSC / 494U;
    break;
  case M1:
    PSC = 50;
    ARL = clk_hz / PSC / 523U;
    break;
  case M2:
    PSC = 50;
    ARL = clk_hz / PSC / 587U;
    break;
  case M3:
    PSC = 50;
    ARL = clk_hz / PSC / 659U;
    break;
  case M4:
    PSC = 50;
    ARL = clk_hz / PSC / 698U;
    break;
  case M5:
    PSC = 50;
    ARL = clk_hz / PSC / 784U;
    break;
  case M6:
    PSC = 50;
    ARL = clk_hz / PSC / 880U;
    break;
  case M7:
    PSC = 50;
    ARL = clk_hz / PSC / 988U;
    break;
  case H1:
    PSC = 50;
    ARL = clk_hz / PSC / 1046U;
    break;
  case H2:
    PSC = 50;
    ARL = clk_hz / PSC / 1175U;
    break;
  case H3:
    PSC = 50;
    ARL = clk_hz / PSC / 1318U;
    break;
  case H4:
    PSC = 50;
    ARL = clk_hz / PSC / 1397U;
    break;
  case H5:
    PSC = 50;
    ARL = clk_hz / PSC / 1568U;
    break;
  case H6:
    PSC = 50;
    ARL = clk_hz / PSC / 1760U;
    break;
  case H7:
    PSC = 50;
    ARL = clk_hz / PSC / 1976U;
    break;
  }
  __HAL_TIM_SET_PRESCALER(s_buzzer_tim, PSC - 1);
  __HAL_TIM_SET_AUTORELOAD(s_buzzer_tim, ARL - 1);
  __HAL_TIM_SetCompare(s_buzzer_tim, s_buzzer_channel, ARL / 2);
}

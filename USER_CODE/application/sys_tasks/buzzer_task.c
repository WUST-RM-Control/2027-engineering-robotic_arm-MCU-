/**
 * @file    buzzer_task.c
 * @brief   基于 20 ms 非阻塞音符步进状态机的蜂鸣器提示音任务
 *
 * @note    [RTOS 任务契约 - 对齐 Core/Src/freertos.c & AGENTS.md]
 *          - 句柄 / 入口 : BuzzerHandle / Buzzer_Task
 *          - 优先级      : osPriorityLow (8)
 *          - 栈空间      : 128 * 4 Bytes
 *          - 周期/触发源 : 50 Hz（20 ms osal_delay_until_ms 非阻塞音符状态机）
 *          - WCET 预算   : <= 30 us（未硬件验证，实机联调需通过 DWT 标定）
 *          - 依赖边界    : 仅通过 osal.h 访问 OS 原语，严禁直接包含 FreeRTOS.h
 */
#include "osal.h"

#include "Buzzer_init.h"
#include <stddef.h>

#define BUZZER_FSM_STEP_MS 20U

typedef struct {
  uint8_t tone;
  uint8_t ticks; /* 持续步数，单位 BUZZER_FSM_STEP_MS (20 ms) */
} buzzer_note_step_t;

static const buzzer_note_step_t s_seq_system_start[] = {
    {M1, 10U}, {P, 3U},  {M2, 10U}, {P, 3U},  {M3, 10U},
    {P, 3U},   {M2, 10U}, {P, 3U},  {M5, 10U}, {P, 3U},
    {M7, 10U}, {P, 3U},  {M6, 25U}, {M5, 13U}, {M6, 37U},
};

static const buzzer_note_step_t s_seq_supercap_on[] = {
    {M1, 10U},
    {M3, 10U},
    {M5, 10U},
};

static const buzzer_note_step_t s_seq_supercap_off[] = {
    {M5, 10U},
    {M3, 10U},
    {M1, 10U},
};

static const buzzer_note_step_t s_seq_aim_on[] = {
    {M7, 3U}, {P, 7U}, {M7, 3U}, {P, 7U}, {M7, 3U}, {P, 7U},
};

static const buzzer_note_step_t s_seq_aim_off[] = {
    {M7, 10U},
    {M5, 10U},
    {M3, 10U},
};

static const buzzer_note_step_t s_seq_speed_all[] = {
    {M1, 4U}, {P, 2U}, {M3, 4U}, {P, 2U}, {M5, 4U},
    {P, 2U},  {M7, 4U}, {P, 2U}, {H1, 4U}, {P, 2U},
};

static const buzzer_note_step_t s_seq_shoot_all[] = {
    {M5, 5U}, {P, 5U}, {M5, 5U}, {P, 5U}, {M5, 5U}, {P, 5U},
    {M5, 5U}, {P, 5U}, {M5, 5U}, {P, 5U}, {M5, 5U}, {P, 5U},
    {M5, 5U}, {P, 5U}, {M5, 5U}, {P, 5U},
};

#define ARRAY_COUNT(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

static const buzzer_note_step_t *
buzzer_lookup_sequence(Buzzer_SoundEffect_EnumTypedef effect, uint8_t *len_out) {
  if (len_out == NULL) {
    return NULL;
  }

  switch ((uint8_t)effect) {
  case Buzzer_SoundEffect_SystemStart:
    *len_out = ARRAY_COUNT(s_seq_system_start);
    return s_seq_system_start;
  case Buzzer_SoundEffect_SuperCap_ON:
    *len_out = ARRAY_COUNT(s_seq_supercap_on);
    return s_seq_supercap_on;
  case Buzzer_SoundEffect_SuperCap_OFF:
    *len_out = ARRAY_COUNT(s_seq_supercap_off);
    return s_seq_supercap_off;
  case Buzzer_SoundEffect_Aim_ON:
    *len_out = ARRAY_COUNT(s_seq_aim_on);
    return s_seq_aim_on;
  case Buzzer_SoundEffect_Aim_OFF:
    *len_out = ARRAY_COUNT(s_seq_aim_off);
    return s_seq_aim_off;
  case Buzzer_SoundEffect_Speed1:
  case Buzzer_SoundEffect_Speed2:
  case Buzzer_SoundEffect_Speed3:
  case Buzzer_SoundEffect_Speed4:
  case Buzzer_SoundEffect_Speed5: {
    uint8_t level = (uint8_t)effect - (uint8_t)Buzzer_SoundEffect_Speed1 + 1U;
    *len_out = (uint8_t)(level * 2U);
    return s_seq_speed_all;
  }
  case Buzzer_SoundEffect_Shoot1:
  case Buzzer_SoundEffect_Shoot2:
  case Buzzer_SoundEffect_Shoot3:
  case Buzzer_SoundEffect_Shoot4:
  case Buzzer_SoundEffect_Shoot5:
  case Buzzer_SoundEffect_Shoot6:
  case Buzzer_SoundEffect_Shoot7:
  case Buzzer_SoundEffect_Shoot8: {
    uint8_t count = (uint8_t)effect - (uint8_t)Buzzer_SoundEffect_Shoot1 + 1U;
    *len_out = (uint8_t)(count * 2U);
    return s_seq_shoot_all;
  }
  default:
    *len_out = 0U;
    return NULL;
  }
}

static void buzzer_silence_output(void) {
  Buzzer_Set_Tone(P);
  Buzzer_Stop();
}

void Buzzer_Task(void *argument) {
  (void)argument;

  osal_sys_wait_ready();

  uint32_t last_wake_ms = osal_time_ms();
  Buzzer_SoundEffect_EnumTypedef cur_effect = Buzzer_SoundEffect_OFF;
  const buzzer_note_step_t *active_seq = NULL;
  uint8_t step_count = 0U;
  uint8_t step_idx = 0U;
  uint8_t remain_ticks = 0U;

  for (;;) {
    Buzzer_SoundEffect_EnumTypedef req = Buzzer_SoundEffect;
    uint8_t retrigger = Buzzer_TakeRetrigger();

    if (req == Buzzer_SoundEffect_OFF) {
      if (active_seq != NULL || cur_effect != Buzzer_SoundEffect_OFF) {
        buzzer_silence_output();
      }
      active_seq = NULL;
      cur_effect = Buzzer_SoundEffect_OFF;
      step_count = 0U;
      step_idx = 0U;
      remain_ticks = 0U;
    } else if (req != cur_effect || retrigger != 0U) {
      /* 支持任意新音效或同音效重播在下一个 20 ms 拍立即抢占旧序列 */
      uint8_t new_len = 0U;
      const buzzer_note_step_t *new_seq = buzzer_lookup_sequence(req, &new_len);
      if (new_seq != NULL && new_len > 0U) {
        active_seq = new_seq;
        cur_effect = req;
        step_count = new_len;
        step_idx = 0U;
        remain_ticks = active_seq[0].ticks;
        Buzzer_Start();
        Buzzer_Set_Tone((Buzzer_Tone_EnumTypedef)active_seq[0].tone);
      } else {
        Buzzer_SoundEffect = Buzzer_SoundEffect_OFF;
        cur_effect = Buzzer_SoundEffect_OFF;
        active_seq = NULL;
        step_count = 0U;
        buzzer_silence_output();
      }
    } else if (active_seq != NULL) {
      if (remain_ticks > 1U) {
        remain_ticks--;
      } else {
        step_idx++;
        if (step_idx >= step_count) {
          Buzzer_SoundEffect = Buzzer_SoundEffect_OFF;
          cur_effect = Buzzer_SoundEffect_OFF;
          active_seq = NULL;
          step_count = 0U;
          step_idx = 0U;
          remain_ticks = 0U;
          buzzer_silence_output();
        } else {
          remain_ticks = active_seq[step_idx].ticks;
          Buzzer_Set_Tone((Buzzer_Tone_EnumTypedef)active_seq[step_idx].tone);
        }
      }
    }

    osal_delay_until_ms(&last_wake_ms, BUZZER_FSM_STEP_MS);
  }
}

#include "FIR.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

int FIR_Init(FIR_Struct_TypeDef *fir, const float *weights, uint16_t taps) {
  if (fir == NULL)
    return -1;
  memset(fir, 0, sizeof(*fir));

  if (weights == NULL || taps < 1U || taps > FIR_MAX_TAPS)
    return -1;

  float sum = 0.0f;
  for (uint16_t k = 0U; k < taps; ++k) {
    float w = weights[k];
    if (!isfinite(w) || w < 0.0f)
      return -1;
    sum += w;
  }
  if (!isfinite(sum) || fabsf(sum - 1.0f) > FIR_WEIGHT_SUM_TOL)
    return -1;

  for (uint16_t k = 0U; k < taps; ++k)
    fir->weights[k] = weights[k];
  fir->taps = taps;
  fir->initialized = 1U;
  return 0;
}

int FIR_Init_Boxcar(FIR_Struct_TypeDef *fir, uint16_t taps) {
  if (fir == NULL)
    return -1;
  if (taps < 1U || taps > FIR_MAX_TAPS) {
    memset(fir, 0, sizeof(*fir));
    return -1;
  }

  float weights[FIR_MAX_TAPS];
  float w = 1.0f / (float)taps;
  for (uint16_t k = 0U; k < taps; ++k)
    weights[k] = w;
  return FIR_Init(fir, weights, taps);
}

int FIR_Reset(FIR_Struct_TypeDef *fir, float initial_value) {
  if (fir == NULL || fir->initialized == 0U || !isfinite(initial_value))
    return -1;

  for (uint16_t k = 0U; k < fir->taps; ++k)
    fir->history[k] = initial_value;
  fir->head = 0U;
  fir->flush_count = fir->taps;
  fir->last_input = initial_value;
  fir->output = initial_value;
  return 0;
}

int FIR_Step(FIR_Struct_TypeDef *fir, float input, float *out) {
  if (fir == NULL || fir->initialized == 0U || fir->taps < 1U ||
      fir->taps > FIR_MAX_TAPS || !isfinite(input))
    return -1;

  /* 直接在循环窗内做 float32 乘加（禁止单步加减滑窗累加，避免长时运行舍入漂移）；
     先保存旧槽位，若乘加出现非有限溢出可无损回滚。 */
  float old_slot = fir->history[fir->head];
  fir->history[fir->head] = input;

  float acc = 0.0f;
  uint16_t idx = fir->head;
  for (uint16_t k = 0U; k < fir->taps; ++k) {
    acc += fir->weights[k] * fir->history[idx];
    idx = (idx == 0U) ? (uint16_t)(fir->taps - 1U) : (uint16_t)(idx - 1U);
  }
  if (!isfinite(acc)) {
    fir->history[fir->head] = old_slot;
    return -1;
  }

  uint16_t next_head = (uint16_t)(fir->head + 1U);
  fir->head = (next_head >= fir->taps) ? 0U : next_head;

  if (fir->flush_count == 0U || input != fir->last_input) {
    fir->flush_count = 1U;
    fir->last_input = input;
  } else if (fir->flush_count < fir->taps) {
    fir->flush_count++;
  }

  fir->output = acc;
  if (out != NULL)
    *out = acc;
  return 0;
}

uint8_t FIR_IsSettled(const FIR_Struct_TypeDef *fir) {
  if (fir == NULL || fir->initialized == 0U || fir->taps < 1U)
    return 0U;
  return (fir->flush_count >= fir->taps) ? 1U : 0U;
}

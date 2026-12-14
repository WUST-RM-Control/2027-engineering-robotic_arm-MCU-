#ifndef FIR_H
#define FIR_H

#include <stdint.h>

/* 固定上限静态循环缓冲（RAM 受限且控制环禁止动态内存分配） */
#define FIR_MAX_TAPS 48U
#define FIR_WEIGHT_SUM_TOL 1e-5f

typedef struct {
  float weights[FIR_MAX_TAPS]; /* 归一化非负抽头权重: h[0] 对应最新输入 */
  float history[FIR_MAX_TAPS]; /* 静态循环历史缓冲区 */
  uint16_t taps;               /* 有效抽头数, 1 <= taps <= FIR_MAX_TAPS */
  uint16_t head;               /* 下一个待写入槽位（最旧样本） */
  uint16_t flush_count;        /* 连续相同/Reset 冲刷拍数，>= taps 表示已冲刷满 */
  float last_input;            /* 上一次有效输入样本 */
  float output;                /* 最近一次滤波输出 */
  uint8_t initialized;         /* 1 = 已完成合法初始化 */
} FIR_Struct_TypeDef;

/* 校验 1 <= taps <= FIR_MAX_TAPS、权重全部有限非负且 |sum(weights)-1| <= 1e-5f。
 * 成功返回 0；失败清零 initialized 并返回 -1。 */
int FIR_Init(FIR_Struct_TypeDef *fir, const float *weights, uint16_t taps);

/* 以等权滑动均值权重 (1/taps) 初始化 FIR（Biagiotti & Melchiorri 平滑器常用）。 */
int FIR_Init_Boxcar(FIR_Struct_TypeDef *fir, uint16_t taps);

/* 以 initial_value 填满循环窗并将冲刷计数置满，成功返回 0，失败返回 -1（不破坏原状态）。 */
int FIR_Reset(FIR_Struct_TypeDef *fir, float initial_value);

/* 推入一个新样本并在循环窗内直接做 float32 MAC 卷积。
 * out 可为 NULL（结果同时写入 fir->output）。非有限输入或未初始化时保持状态不变并返回 -1。 */
int FIR_Step(FIR_Struct_TypeDef *fir, float input, float *out);

/* 返回 1 表示已初始化且历史窗口已完全被同值输入或 Reset 冲刷满。 */
uint8_t FIR_IsSettled(const FIR_Struct_TypeDef *fir);

#endif /* FIR_H */

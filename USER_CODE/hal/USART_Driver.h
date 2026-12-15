#ifndef __USART_Driver__
#define __USART_Driver__

#include "main.h"
#include <stdint.h>

/**
 * @brief UART HAL 回调表（由上层 comm_core 注册，解除 hal -> device 反向依赖）
 */
typedef struct {
  void (*on_rx_event_from_isr)(void *hw, uint16_t size);
  void (*on_tx_cplt_from_isr)(void *hw);
  void (*on_error_from_isr)(void *hw, uint8_t tx_aborted);
  int (*send_bytes)(void *hw, const uint8_t *data, uint16_t len);
  void (*on_init_start_rx)(void);
} usart_hal_cb_t;

/* 注册 UART 中断与初始化回调（传入 NULL 可解绑） */
void USART_RegisterCallbacks(const usart_hal_cb_t *cb);

/* 启动已注册的串口 DMA 接收（调用已注册的 on_init_start_rx 钩子） */
void USART_Init(void);

/* 底层纯外设 DMA 收发与错误自愈原语 */
void USART_StartRxDma(void *huart, uint8_t *buf, uint16_t cap);
int USART_StartTxDma(void *huart, const uint8_t *data, uint16_t len);
void USART_RecoverDma(void *huart, uint8_t *buf, uint16_t cap);

/* 中断服务转发接口（由 USER_CODE/INT/uart_callback.c 调用） */
void USART_RxEventHandler_FromISR(UART_HandleTypeDef *huart, uint16_t size);
void USART_TxCpltHandler_FromISR(UART_HandleTypeDef *huart);
void USART_ErrorHandler_FromISR(UART_HandleTypeDef *huart);

#if 0 /* STM32H723 未启用 UART4；待串口映射确认后按实际端口提供 Printf 接口 */
void UART4_Printf(const char *fmt, ...);
#endif
void UART5_Printf(const char *fmt, ...);

#endif

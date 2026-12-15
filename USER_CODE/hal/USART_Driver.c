//=====================================================================================
//                    USART_Driver[USART通信驱动]
//      仅提供纯 UART DMA 收发与中断转发，经回调表解耦上层 comm_core
//=====================================================================================

#include "USART_Driver.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>

static usart_hal_cb_t s_usart_cb = {0};

void USART_RegisterCallbacks(const usart_hal_cb_t *cb) {
  if (cb == NULL) {
    s_usart_cb = (usart_hal_cb_t){0};
    return;
  }
  s_usart_cb = *cb;
}

void USART_StartRxDma(void *huart, uint8_t *buf, uint16_t cap) {
  if (huart == NULL || buf == NULL || cap == 0U) {
    return;
  }

  /* 保持开启 DMA_IT_HT，使能 HT+TC+IDLE 全流式增量搬运 */
  (void)HAL_UARTEx_ReceiveToIdle_DMA((UART_HandleTypeDef *)huart, buf, cap);
}

int USART_StartTxDma(void *huart, const uint8_t *data, uint16_t len) {
  if (huart == NULL || data == NULL || len == 0U) {
    return -1;
  }

  HAL_StatusTypeDef st =
      HAL_UART_Transmit_DMA((UART_HandleTypeDef *)huart, data, len);
  if (st == HAL_OK) {
    return 0;
  }
  if (st == HAL_BUSY) {
    return 1;
  }
  return -1;
}

void USART_RecoverDma(void *huart, uint8_t *buf, uint16_t cap) {
  if (huart == NULL) {
    return;
  }

  UART_HandleTypeDef *u = (UART_HandleTypeDef *)huart;
  (void)HAL_UART_AbortReceive(u);
  __HAL_UART_CLEAR_FLAG(u, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF |
                               UART_CLEAR_PEF | UART_CLEAR_IDLEF);
  USART_StartRxDma(u, buf, cap);
}

void USART_RxEventHandler_FromISR(UART_HandleTypeDef *huart, uint16_t size) {
  if (huart == NULL || s_usart_cb.on_rx_event_from_isr == NULL) {
    return;
  }
  s_usart_cb.on_rx_event_from_isr(huart, size);
}

void USART_TxCpltHandler_FromISR(UART_HandleTypeDef *huart) {
  if (huart == NULL || s_usart_cb.on_tx_cplt_from_isr == NULL) {
    return;
  }
  s_usart_cb.on_tx_cplt_from_isr(huart);
}

void USART_ErrorHandler_FromISR(UART_HandleTypeDef *huart) {
  if (huart == NULL || s_usart_cb.on_error_from_isr == NULL) {
    return;
  }
  uint8_t tx_aborted = 0U;
#ifdef HAL_UART_ERROR_DMA
  /* DMA 错误时 HAL 的 UART_DMAError 已中止 TX 并置 gState=READY，不会再触发 TxCplt */
  if ((huart->ErrorCode & HAL_UART_ERROR_DMA) != 0U &&
      huart->gState == HAL_UART_STATE_READY) {
    tx_aborted = 1U;
  }
#endif
  s_usart_cb.on_error_from_isr(huart, tx_aborted);
}

/**
 * @brief 串口初始化：通过上层注册的钩子启动所有已绑定硬件的串口循环 DMA 接收
 */
void USART_Init(void) {
  if (s_usart_cb.on_init_start_rx != NULL) {
    s_usart_cb.on_init_start_rx();
  }
}

static void usart_vprintf_port(UART_HandleTypeDef *huart, const char *fmt,
                               va_list ap) {
  if (huart == NULL || fmt == NULL || s_usart_cb.send_bytes == NULL) {
    return;
  }

  char buf[128];
  int ret = vsnprintf(buf, sizeof(buf), fmt, ap);
  if (ret <= 0) {
    return;
  }
  uint16_t len = ((size_t)ret >= sizeof(buf)) ? (uint16_t)(sizeof(buf) - 1U)
                                              : (uint16_t)ret;
  (void)s_usart_cb.send_bytes(huart, (const uint8_t *)buf, len);
}

#if 0 /* STM32H723 未配置 huart4，暂屏蔽以避免构建报错 */
void UART4_Printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  usart_vprintf_port(&huart4, fmt, ap);
  va_end(ap);
}
#endif

void UART5_Printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  usart_vprintf_port(&huart5, fmt, ap);
  va_end(ap);
}

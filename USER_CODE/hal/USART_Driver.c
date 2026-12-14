//=====================================================================================
//                    USART_Driver[USART通信驱动]
//      负责全串口 DMA_CIRCULAR 接收启动、增量切片写入端口 rx_ring 与错误自愈
//=====================================================================================

#include "USART_Driver.h"
#include "comm_core.h"
#include "comm_init.h"
#include <stdarg.h>
#include <stdio.h>

void USART_PortStartRx(struct comm_port_t *port) {
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA ||
      port->hw == NULL || port->rx_dma_buf == NULL || port->rx_dma_cap == 0U) {
    return;
  }

  /* 阶段 2 保持开启 DMA_IT_HT，使能 HT+TC+IDLE 全流式增量搬运进 rx_ring */
  port->last_dma_pos = 0U;
  port->rx_err_req = 0U;
  (void)HAL_UARTEx_ReceiveToIdle_DMA((UART_HandleTypeDef *)port->hw,
                                     port->rx_dma_buf, port->rx_dma_cap);
}

int USART_PortStartTx(struct comm_port_t *port, const uint8_t *data,
                      uint16_t len) {
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA ||
      port->hw == NULL || data == NULL || len == 0U) {
    return -1;
  }

  HAL_StatusTypeDef st =
      HAL_UART_Transmit_DMA((UART_HandleTypeDef *)port->hw, data, len);
  if (st == HAL_OK) {
    return 0;
  }
  if (st == HAL_BUSY) {
    return 1;
  }
  return -1;
}

void USART_PortRecover(struct comm_port_t *port) {
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA || port->hw == NULL) {
    return;
  }

  /* 先清除恢复请求再重启外设，防止恢复期间新到的错误标记被覆盖 */
  port->rx_err_req = 0U;
  UART_HandleTypeDef *huart = (UART_HandleTypeDef *)port->hw;
  (void)HAL_UART_AbortReceive(huart);
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF |
                                   UART_CLEAR_NEF | UART_CLEAR_PEF |
                                   UART_CLEAR_IDLEF);
  USART_PortStartRx(port);
}

void USART_RxEventHandler_FromISR(UART_HandleTypeDef *huart, uint16_t size) {
  comm_port_t *port = comm_find_port_by_hw(huart);
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA ||
      port->rx_dma_buf == NULL || port->rx_dma_cap == 0U) {
    return;
  }

  uint16_t cap = port->rx_dma_cap;
  uint16_t cur_pos = (size > cap) ? cap : size;
  uint16_t last_pos = port->last_dma_pos;

  /* 启用 DMA_IT_HT 后，相邻两轮必经过 cap/2；cur_pos == last_pos 时均为重复上报（含回绕点 cap 处 TC 与 IDLE 的任意顺序重复），直接忽略 */
  if (cur_pos == last_pos) {
    return;
  }

  if (cur_pos > last_pos) {
    comm_core_rx_push_from_isr(port, &port->rx_dma_buf[last_pos],
                               (uint16_t)(cur_pos - last_pos));
  } else {
    /* DMA 循环缓冲回绕：先写尾部，再写头部 */
    uint16_t tail = (uint16_t)(cap - last_pos);
    if (tail > 0U) {
      comm_core_rx_push_from_isr(port, &port->rx_dma_buf[last_pos], tail);
    }
    if (cur_pos > 0U) {
      comm_core_rx_push_from_isr(port, &port->rx_dma_buf[0], cur_pos);
    }
  }

  port->last_dma_pos = cur_pos;
}

void USART_TxCpltHandler_FromISR(UART_HandleTypeDef *huart) {
  comm_port_t *port = comm_find_port_by_hw(huart);
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA) {
    return;
  }
  comm_core_on_tx_cplt_from_isr(port);
}

void USART_ErrorHandler_FromISR(UART_HandleTypeDef *huart) {
  comm_port_t *port = comm_find_port_by_hw(huart);
  if (port == NULL) {
    return;
  }
#ifdef HAL_UART_ERROR_DMA
  /* DMA 错误时 HAL 的 UART_DMAError 已中止 TX 并置 gState=READY，不会再触发 TxCplt */
  if ((huart->ErrorCode & HAL_UART_ERROR_DMA) != 0U &&
      huart->gState == HAL_UART_STATE_READY) {
    comm_core_on_tx_error_from_isr(port);
  }
#endif
  comm_core_report_error_from_isr(port);
}

/**
 * @brief 串口初始化：确保端口表已注册并启动全部串口循环 DMA 接收
 */
void USART_Init(void) {
  (void)comm_init();

  uint16_t count = comm_core_port_count();
  for (uint16_t i = 0U; i < count; i++) {
    comm_port_t *port = comm_core_port_get(i);
    if (port != NULL && port->bus_type == COMM_BUS_UART_DMA) {
      USART_PortStartRx(port);
    }
  }
}

static void usart_vprintf_port(const UART_HandleTypeDef *huart, const char *fmt,
                               va_list ap) {
  if (huart == NULL || fmt == NULL) {
    return;
  }

  char buf[128];
  int ret = vsnprintf(buf, sizeof(buf), fmt, ap);
  if (ret <= 0) {
    return;
  }
  uint16_t len = ((size_t)ret >= sizeof(buf))
                     ? (uint16_t)(sizeof(buf) - 1U)
                     : (uint16_t)ret;
  comm_port_t *port = comm_find_port_by_hw(huart);
  if (port != NULL) {
    (void)comm_send(port, (const uint8_t *)buf, len);
  }
}

void UART4_Printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  usart_vprintf_port(&huart4, fmt, ap);
  va_end(ap);
}

void UART5_Printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  usart_vprintf_port(&huart5, fmt, ap);
  va_end(ap);
}

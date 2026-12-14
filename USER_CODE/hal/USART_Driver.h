#ifndef __USART_Driver__
#define __USART_Driver__

#include "main.h"

struct comm_port_t;

void USART_Init(void);

/* 端口 DMA 接收启动、非阻塞 DMA 发送启动与任务上下文错误自愈接口 */
void USART_PortStartRx(struct comm_port_t *port);
int USART_PortStartTx(struct comm_port_t *port, const uint8_t *data,
                      uint16_t len);
void USART_PortRecover(struct comm_port_t *port);

/* 中断服务转发接口（由 USER_CODE/int/uart_callback.c 调用） */
void USART_RxEventHandler_FromISR(UART_HandleTypeDef *huart, uint16_t size);
void USART_TxCpltHandler_FromISR(UART_HandleTypeDef *huart);
void USART_ErrorHandler_FromISR(UART_HandleTypeDef *huart);

void UART4_Printf(const char *fmt, ...);
void UART5_Printf(const char *fmt, ...);

#endif

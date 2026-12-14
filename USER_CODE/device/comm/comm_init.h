#ifndef __COMM_INIT_H__
#define __COMM_INIT_H__

#include "comm_core.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  COMM_PORT_UART1_SBUS = 0,
  COMM_PORT_UART2_RS485_2,
  COMM_PORT_UART3_RS485_1,
  COMM_PORT_UART4_IMAGELINK,
  COMM_PORT_UART5_REFEREE,
  COMM_PORT_USB,
  COMM_PORT_COUNT
} comm_port_id_t;

extern comm_port_t g_comm_ports[COMM_PORT_COUNT];

/* 注册板级通信端口表并初始化底层 RingBuffer/协议（幂等，返回 0 成功） */
int comm_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_INIT_H__ */

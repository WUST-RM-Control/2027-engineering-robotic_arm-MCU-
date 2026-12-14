#ifndef __USB_DRIVER__
#define __USB_DRIVER__

#include "main.h"

struct comm_port_t;

void USB_Init(void);

uint8_t USB_Send(uint8_t *Data, uint16_t Length); // 返回 0（USBD_OK）= 已开始发送
void USB_ReceiveCallback(uint8_t *buf, uint32_t len);

/* USB CDC ISR 推包、非阻塞 TX 续发与背压控制接口（供 usbd_cdc_if.c 与 comm_core 调用） */
uint8_t USB_Driver_RxPushFromISR(const uint8_t *buf, uint32_t len);
int USB_Driver_StartTx(struct comm_port_t *port, const uint8_t *data,
                       uint16_t len);
void USB_Driver_TxCpltFromISR(void);
void USB_Driver_ResumeRx(struct comm_port_t *port);
void USB_Driver_OnReset(void);

void USB_Printf(const char *fmt, ...);

#endif

#ifndef __USB_DRIVER__
#define __USB_DRIVER__

#include "main.h"
#include <stdint.h>

/**
 * @brief USB CDC HAL 回调表（由上层 comm_core 注册，解除 hal -> device 反向依赖）
 */
typedef struct {
  /* 返回 1 表示上层 RX 环剩余空间不足以接收下一包，需暂停 USB 重臂 */
  uint8_t (*on_rx_from_isr)(void *hw, const uint8_t *buf, uint32_t len);
  void (*on_tx_cplt_from_isr)(void *hw);
  void (*on_reset)(void *hw);
  int (*send_bytes)(void *hw, const uint8_t *data, uint16_t len);
} usb_hal_cb_t;

void USB_RegisterCallbacks(const usb_hal_cb_t *cb);
void *USB_Driver_GetHwHandle(void);
uint16_t USB_Driver_GetRxPacketSize(void);

uint8_t USB_Send(uint8_t *Data, uint16_t Length); // 返回 0（USBD_OK）= 已开始发送
void USB_ReceiveCallback(uint8_t *buf, uint32_t len);

/* USB CDC ISR 推包、非阻塞 TX 续发与重臂原语（供 usbd_cdc_if.c 与 comm_core 调用） */
uint8_t USB_Driver_RxPushFromISR(const uint8_t *buf, uint32_t len);
int USB_Driver_StartTxRaw(const uint8_t *data, uint16_t len);
void USB_Driver_TxCpltFromISR(void);
void USB_Driver_ReArmRx(void);
void USB_Driver_OnReset(void);

void USB_Printf(const char *fmt, ...);

#endif

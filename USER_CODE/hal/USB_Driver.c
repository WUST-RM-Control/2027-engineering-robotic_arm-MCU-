#include "USB_Driver.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

uint8_t USB_Data[64] = {0};
uint32_t USB_Tick = 0;

extern USBD_HandleTypeDef hUsbDeviceHS;
extern uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];

static usb_hal_cb_t s_usb_cb = {0};

void USB_RegisterCallbacks(const usb_hal_cb_t *cb) {
  if (cb == NULL) {
    s_usb_cb = (usb_hal_cb_t){0};
    return;
  }
  s_usb_cb = *cb;
}

void *USB_Driver_GetHwHandle(void) { return &hUsbDeviceHS; }

uint16_t USB_Driver_GetRxPacketSize(void) {
  return (uint16_t)CDC_DATA_FS_MAX_PACKET_SIZE;
}

/**
 * @brief USB发送数据
 * @note  不复制数据：返回 USBD_OK 之后、这一包发完之前，Data 的内容不能改。
 *        下一次调用返回 USBD_OK 时，上一包一定已经发完
 * @return USBD_OK 已开始发送；USBD_BUSY 上一包还没发完；USBD_FAIL USB 还没枚举
 */
uint8_t USB_Send(uint8_t *Data, uint16_t Length) {
  /* 没插电脑、还没枚举时 CDC 句柄为空，CDC_Transmit_HS 会解引用空指针 */
  if (hUsbDeviceHS.pClassData == NULL) {
    return USBD_FAIL;
  }
  return CDC_Transmit_HS(Data, Length);
}

uint8_t USB_Driver_RxPushFromISR(const uint8_t *buf, uint32_t len) {
  if (buf != NULL && len > 0U) {
    uint32_t copy_len =
        (len > sizeof(USB_Data)) ? (uint32_t)sizeof(USB_Data) : len;
    memcpy(USB_Data, buf, copy_len);
    USB_Tick++;
  }

  if (s_usb_cb.on_rx_from_isr == NULL) {
    return 0U;
  }
  return s_usb_cb.on_rx_from_isr(&hUsbDeviceHS, buf, len);
}

void USB_Driver_ReArmRx(void) {
  if (hUsbDeviceHS.pClassData == NULL) {
    return;
  }
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  USBD_CDC_ReceivePacket(&hUsbDeviceHS);
}

void USB_Driver_OnReset(void) {
  if (s_usb_cb.on_reset != NULL) {
    s_usb_cb.on_reset(&hUsbDeviceHS);
  }
}

int USB_Driver_StartTxRaw(const uint8_t *data, uint16_t len) {
  if (data == NULL || len == 0U || hUsbDeviceHS.pClassData == NULL) {
    return -1;
  }

  uint8_t rc = CDC_Transmit_HS((uint8_t *)(uintptr_t)data, len);
  if (rc == USBD_OK) {
    return 0;
  }
  if (rc == USBD_BUSY) {
    return 1;
  }
  return -1;
}

void USB_Driver_TxCpltFromISR(void) {
  if (s_usb_cb.on_tx_cplt_from_isr != NULL) {
    s_usb_cb.on_tx_cplt_from_isr(&hUsbDeviceHS);
  }
}

/**
 * @brief USB接收数据回调函数（兼容旧接口）
 */
void USB_ReceiveCallback(uint8_t *buf, uint32_t len) {
  (void)USB_Driver_RxPushFromISR(buf, len);
}

/**
 * @brief USB_Printf（经上层回调非阻塞入队并由 CDC_TransmitCplt_HS 续发）
 */
void USB_Printf(const char *fmt, ...) {
  if (fmt == NULL || hUsbDeviceHS.pClassData == NULL ||
      s_usb_cb.send_bytes == NULL) {
    return;
  }

  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  int ret = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  if (ret <= 0) {
    return;
  }
  uint16_t len = ((size_t)ret >= sizeof(buf)) ? (uint16_t)(sizeof(buf) - 1U)
                                              : (uint16_t)ret;
  (void)s_usb_cb.send_bytes(&hUsbDeviceHS, (const uint8_t *)buf, len);
}

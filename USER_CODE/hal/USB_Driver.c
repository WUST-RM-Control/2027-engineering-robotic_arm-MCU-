#include "USB_Driver.h"
#include "comm_core.h"
#include "comm_os.h"
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

uint8_t USB_Data[64] = {0};
uint32_t USB_Tick = 0;

extern USBD_HandleTypeDef hUsbDeviceFS;
extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/**
 * @brief USB发送数据
 * @note  不复制数据：返回 USBD_OK 之后、这一包发完之前，Data 的内容不能改。
 *        下一次调用返回 USBD_OK 时，上一包一定已经发完
 * @return USBD_OK 已开始发送；USBD_BUSY 上一包还没发完；USBD_FAIL USB 还没枚举
 */
uint8_t USB_Send(uint8_t *Data, uint16_t Length) {
  /* 没插电脑、还没枚举时 CDC 句柄为空，CDC_Transmit_FS 会解引用空指针 */
  if (hUsbDeviceFS.pClassData == NULL) {
    return USBD_FAIL;
  }
  return CDC_Transmit_FS(Data, Length);
}

uint8_t USB_Driver_RxPushFromISR(const uint8_t *buf, uint32_t len) {
  if (buf != NULL && len > 0U) {
    uint32_t copy_len =
        (len > sizeof(USB_Data)) ? (uint32_t)sizeof(USB_Data) : len;
    memcpy(USB_Data, buf, copy_len);
    USB_Tick++;
  }

  comm_port_t *port = comm_find_port_by_hw(&hUsbDeviceFS);
  if (port == NULL || port->rx_ring_mem == NULL || port->proto == NULL) {
    return 0U;
  }

  if (buf != NULL && len > 0U) {
    uint16_t push_len = (len > 0xFFFFU) ? 0xFFFFU : (uint16_t)len;
    comm_core_rx_push_from_isr(port, buf, push_len);
  }

  /* 写入当前包后剩余不足 1 个全速包（64B）时暂停重臂，触发 USB 硬件 NAK 流控 */
  if (RingBuffer_Free(&port->rx_ring) < CDC_DATA_FS_MAX_PACKET_SIZE) {
    port->usb_rx_paused = 1U;
    return 1U;
  }

  port->usb_rx_paused = 0U;
  return 0U;
}

void USB_Driver_ResumeRx(struct comm_port_t *port) {
  if (port == NULL || port->bus_type != COMM_BUS_USB_CDC ||
      hUsbDeviceFS.pClassData == NULL) {
    return;
  }

  uint32_t primask = comm_os_irq_save();
  if (port->usb_rx_paused != 0U &&
      RingBuffer_Free(&port->rx_ring) >= CDC_DATA_FS_MAX_PACKET_SIZE) {
    port->usb_rx_paused = 0U;
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  }
  comm_os_irq_restore(primask);
}

void USB_Driver_OnReset(void) {
  comm_port_t *port = comm_find_port_by_hw(&hUsbDeviceFS);
  if (port != NULL) {
    port->usb_rx_paused = 0U;
    comm_core_reset_tx(port);
  }
}

int USB_Driver_StartTx(struct comm_port_t *port, const uint8_t *data,
                       uint16_t len) {
  if (port == NULL || port->bus_type != COMM_BUS_USB_CDC || data == NULL ||
      len == 0U || hUsbDeviceFS.pClassData == NULL) {
    return -1;
  }

  uint8_t rc = CDC_Transmit_FS((uint8_t *)(uintptr_t)data, len);
  if (rc == USBD_OK) {
    return 0;
  }
  if (rc == USBD_BUSY) {
    return 1;
  }
  return -1;
}

void USB_Driver_TxCpltFromISR(void) {
  comm_port_t *port = comm_find_port_by_hw(&hUsbDeviceFS);
  if (port != NULL) {
    comm_core_on_tx_cplt_from_isr(port);
  }
}

/**
 * @brief USB接收数据回调函数（兼容旧接口）
 */
void USB_ReceiveCallback(uint8_t *buf, uint32_t len) {
  (void)USB_Driver_RxPushFromISR(buf, len);
}

/**
 * @brief USB_Printf（经 comm_send 非阻塞入队并由 CDC_TransmitCplt_FS 续发）
 */
void USB_Printf(const char *fmt, ...) {
  if (fmt == NULL || hUsbDeviceFS.pClassData == NULL) {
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
  uint16_t len = ((size_t)ret >= sizeof(buf))
                     ? (uint16_t)(sizeof(buf) - 1U)
                     : (uint16_t)ret;
  comm_port_t *port = comm_find_port_by_hw(&hUsbDeviceFS);
  if (port != NULL) {
    (void)comm_send(port, (const uint8_t *)buf, len);
  }
}

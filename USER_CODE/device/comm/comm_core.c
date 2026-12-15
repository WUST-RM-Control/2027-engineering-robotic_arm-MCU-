#include "comm_core.h"
#include "USART_Driver.h"
#include "USB_Driver.h"
#include "osal.h"
#include <string.h>

static comm_port_t *s_ports = NULL;
static uint16_t s_port_count = 0U;

/* 所有端口共用的唯一线性预读暂存区，避免在任务栈上分配大数组 */
static uint8_t s_scratch[COMM_RX_SCRATCH_SIZE];

static int is_power_of_two_u16(uint16_t n) {
  return (n != 0U) && ((n & (uint16_t)(n - 1U)) == 0U);
}

/* 必须在关中断临界区内调用：取 tx_ring 首段连续内存并启动硬件发送 */
static int comm_core_try_kick_tx_locked(comm_port_t *port) {
  if (port == NULL || port->tx_ring_mem == NULL || port->tx_busy != 0U) {
    return 0;
  }

  uint32_t cnt = RingBuffer_Count(&port->tx_ring);
  if (cnt == 0U) {
    return 0;
  }

  uint32_t pos = port->tx_ring.readIdx & port->tx_ring.mask;
  uint32_t tail = port->tx_ring.maxElems - pos;
  uint32_t chunk_u32 = (cnt < tail) ? cnt : tail;
  if (chunk_u32 > 0xFFFFU) {
    chunk_u32 = 0xFFFFU;
  }

  uint16_t chunk = (uint16_t)chunk_u32;
  const uint8_t *ptr = ((const uint8_t *)port->tx_ring.pBuffer) + pos;

  /* 先锁在途状态再触发外设，避免高速外设在本函数返回前已完成传输 */
  port->tx_busy = 1U;
  port->tx_inflight_len = chunk;

  int rc = -1;
  if (port->bus_type == COMM_BUS_UART_DMA) {
    rc = USART_StartTxDma(port->hw, ptr, chunk);
  } else if (port->bus_type == COMM_BUS_USB_CDC) {
    rc = USB_Driver_StartTxRaw(ptr, chunk);
  }

  if (rc != 0) {
    port->tx_busy = 0U;
    port->tx_inflight_len = 0U;
    return rc;
  }

  return 0;
}

/*===| 供 hal/USART_Driver 与 hal/USB_Driver 回调的适配函数（L4 -> L2 注册） |===*/

static void comm_hal_uart_start_all_rx(void) {
  if (s_ports == NULL) {
    return;
  }
  for (uint16_t i = 0U; i < s_port_count; i++) {
    comm_port_t *port = &s_ports[i];
    if (port->bus_type == COMM_BUS_UART_DMA && port->hw != NULL &&
        port->rx_dma_buf != NULL && port->rx_dma_cap > 0U) {
      port->last_dma_pos = 0U;
      port->rx_err_req = 0U;
      USART_StartRxDma(port->hw, port->rx_dma_buf, port->rx_dma_cap);
    }
  }
}

static void comm_hal_uart_rx_event_from_isr(void *hw, uint16_t size) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port == NULL || port->bus_type != COMM_BUS_UART_DMA ||
      port->rx_dma_buf == NULL || port->rx_dma_cap == 0U) {
    return;
  }

  uint16_t cap = port->rx_dma_cap;
  uint16_t cur_pos = (size > cap) ? cap : size;
  uint16_t last_pos = port->last_dma_pos;

  /* 启用 DMA_IT_HT 后，cur_pos == last_pos 为重复上报（含回绕点 TC/IDLE 重复），直接忽略 */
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

static void comm_hal_uart_tx_cplt_from_isr(void *hw) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port != NULL && port->bus_type == COMM_BUS_UART_DMA) {
    comm_core_on_tx_cplt_from_isr(port);
  }
}

static void comm_hal_uart_error_from_isr(void *hw, uint8_t tx_aborted) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port == NULL) {
    return;
  }
  if (tx_aborted != 0U) {
    comm_core_on_tx_error_from_isr(port);
  }
  comm_core_report_error_from_isr(port);
}

static int comm_hal_send_by_hw(void *hw, const uint8_t *data, uint16_t len) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port == NULL) {
    return -1;
  }
  return comm_send(port, data, len);
}

static uint8_t comm_hal_usb_rx_from_isr(void *hw, const uint8_t *buf,
                                        uint32_t len) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port == NULL || port->rx_ring_mem == NULL || port->proto == NULL) {
    return 0U;
  }

  if (buf != NULL && len > 0U) {
    uint16_t push_len = (len > 0xFFFFU) ? 0xFFFFU : (uint16_t)len;
    comm_core_rx_push_from_isr(port, buf, push_len);
  }

  /* 写入当前包后剩余不足 1 个包时暂停重臂，触发 USB 硬件 NAK 流控 */
  if (RingBuffer_Free(&port->rx_ring) < USB_Driver_GetRxPacketSize()) {
    port->usb_rx_paused = 1U;
    return 1U;
  }

  port->usb_rx_paused = 0U;
  return 0U;
}

static void comm_hal_usb_tx_cplt_from_isr(void *hw) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port != NULL) {
    comm_core_on_tx_cplt_from_isr(port);
  }
}

static void comm_hal_usb_on_reset(void *hw) {
  comm_port_t *port = comm_find_port_by_hw(hw);
  if (port != NULL) {
    port->usb_rx_paused = 0U;
    comm_core_reset_tx(port);
  }
}

static void comm_core_bind_hal_callbacks(void) {
  static const usart_hal_cb_t s_uart_cb = {
      .on_rx_event_from_isr = comm_hal_uart_rx_event_from_isr,
      .on_tx_cplt_from_isr = comm_hal_uart_tx_cplt_from_isr,
      .on_error_from_isr = comm_hal_uart_error_from_isr,
      .send_bytes = comm_hal_send_by_hw,
      .on_init_start_rx = comm_hal_uart_start_all_rx,
  };
  static const usb_hal_cb_t s_usb_cb = {
      .on_rx_from_isr = comm_hal_usb_rx_from_isr,
      .on_tx_cplt_from_isr = comm_hal_usb_tx_cplt_from_isr,
      .on_reset = comm_hal_usb_on_reset,
      .send_bytes = comm_hal_send_by_hw,
  };
  USART_RegisterCallbacks(&s_uart_cb);
  USB_RegisterCallbacks(&s_usb_cb);
}

static void comm_core_usb_resume_rx(comm_port_t *port) {
  if (port == NULL || port->bus_type != COMM_BUS_USB_CDC) {
    return;
  }

  uint32_t primask = osal_irq_save();
  if (port->usb_rx_paused != 0U &&
      RingBuffer_Free(&port->rx_ring) >= USB_Driver_GetRxPacketSize()) {
    port->usb_rx_paused = 0U;
    USB_Driver_ReArmRx();
  }
  osal_irq_restore(primask);
}

int comm_core_register_ports(comm_port_t *ports, uint16_t count) {
  if (ports == NULL || count == 0U || count > COMM_PORT_MAX) {
    return -1;
  }

  for (uint16_t i = 0U; i < count; i++) {
    comm_port_t *p = &ports[i];
    if (p->rx_ring_mem == NULL || !is_power_of_two_u16(p->rx_ring_size)) {
      return -1;
    }
    if (p->tx_ring_mem != NULL && !is_power_of_two_u16(p->tx_ring_size)) {
      return -1;
    }

    p->port_idx = (uint8_t)i;
    p->last_dma_pos = 0U;
    p->tx_busy = 0U;
    p->tx_inflight_len = 0U;
    p->rx_err_req = 0U;
    p->usb_rx_paused = 0U;
    p->online_rx_ping = 0U;
    p->rx_online = 0U;

    p->rx_bytes = 0U;
    p->rx_frames = 0U;
    p->rx_drop_bytes = 0U;
    p->rx_ring_overflow = 0U;
    p->hw_err_count = 0U;
    p->tx_bytes = 0U;
    p->tx_ring_overflow = 0U;
    p->last_rx_ms = 0U;

    RingBuffer_Init(&p->rx_ring, p->rx_ring_mem, p->rx_ring_size, 1U);
    if (p->tx_ring_mem != NULL) {
      RingBuffer_Init(&p->tx_ring, p->tx_ring_mem, p->tx_ring_size, 1U);
    } else {
      memset(&p->tx_ring, 0, sizeof(p->tx_ring));
    }
  }

  s_ports = ports;
  s_port_count = count;

  comm_core_bind_hal_callbacks();

  for (uint16_t i = 0U; i < s_port_count; i++) {
    if (s_ports[i].proto != NULL && s_ports[i].proto->on_init != NULL) {
      s_ports[i].proto->on_init(&s_ports[i]);
    }
  }

  return 0;
}

uint32_t comm_core_all_ports_mask(void) {
  if (s_port_count == 0U) {
    return 0U;
  }
  if (s_port_count >= 31U) {
    return 0x7FFFFFFFUL;
  }
  return (1UL << s_port_count) - 1UL;
}

uint16_t comm_core_port_count(void) { return s_port_count; }

comm_port_t *comm_core_port_get(uint16_t idx) {
  if (s_ports == NULL || idx >= s_port_count) {
    return NULL;
  }
  return &s_ports[idx];
}

comm_port_t *comm_find_port_by_hw(const void *hw) {
  if (s_ports == NULL || hw == NULL) {
    return NULL;
  }
  for (uint16_t i = 0U; i < s_port_count; i++) {
    if (s_ports[i].hw == hw) {
      return &s_ports[i];
    }
  }
  return NULL;
}

void comm_core_rx_push_from_isr(comm_port_t *port, const uint8_t *data,
                                uint16_t len) {
  if (port == NULL || data == NULL || len == 0U || port->rx_ring_mem == NULL ||
      port->proto == NULL) {
    return;
  }

  if (RingBuffer_WriteFromISR(&port->rx_ring, data, len) == RB_OK) {
    port->rx_bytes += len;
    port->last_rx_ms = osal_time_ms();
  } else {
    port->rx_ring_overflow++;
  }

  osal_comm_notify_from_isr(port->port_idx);
}

void comm_core_report_error_from_isr(comm_port_t *port) {
  if (port == NULL) {
    return;
  }
  port->hw_err_count++;
  port->rx_err_req = 1U;
  osal_comm_notify_from_isr(port->port_idx);
}

int comm_send(comm_port_t *port, const uint8_t *data, uint16_t len) {
  if (port == NULL || data == NULL || len == 0U || port->tx_ring_mem == NULL) {
    return -1;
  }

  uint32_t primask = osal_irq_save();
  if (RingBuffer_Write(&port->tx_ring, data, len) != RB_OK) {
    port->tx_ring_overflow++;
    osal_irq_restore(primask);
    return -1;
  }

  /* tx_busy == 0 时立即发起首段发送；若外设正被 USB_Send 临时占用(rc > 0)则保留入队等 TxCplt 续发 */
  if (port->tx_busy == 0U) {
    int rc = comm_core_try_kick_tx_locked(port);
    if (rc < 0) {
      port->tx_ring.writeIdx -= len;
      osal_irq_restore(primask);
      return -1;
    }
  }

  osal_irq_restore(primask);
  return 0;
}

void comm_core_on_tx_cplt_from_isr(comm_port_t *port) {
  if (port == NULL || port->tx_ring_mem == NULL) {
    return;
  }

  uint32_t primask = osal_irq_save();
  if (port->tx_busy != 0U) {
    uint16_t done = port->tx_inflight_len;
    if (done > 0U && RingBuffer_Count(&port->tx_ring) >= done) {
      RingBuffer_Skip(&port->tx_ring, done);
      port->tx_bytes += done;
    }
    port->tx_busy = 0U;
    port->tx_inflight_len = 0U;
  }
  /* 无论刚完成的是 tx_ring 分片还是 USB_Send 直发包，队列非空即链式续发下一段 */
  (void)comm_core_try_kick_tx_locked(port);
  osal_irq_restore(primask);
}

void comm_core_on_tx_error_from_isr(comm_port_t *port) {
  if (port == NULL || port->tx_ring_mem == NULL) {
    return;
  }

  uint32_t primask = osal_irq_save();
  if (port->tx_busy != 0U) {
    uint16_t aborted = port->tx_inflight_len;
    if (aborted > 0U && RingBuffer_Count(&port->tx_ring) >= aborted) {
      RingBuffer_Skip(&port->tx_ring, aborted);
    }
    port->tx_busy = 0U;
    port->tx_inflight_len = 0U;
  }
  osal_irq_restore(primask);
}

void comm_core_reset_tx(comm_port_t *port) {
  if (port == NULL || port->tx_ring_mem == NULL) {
    return;
  }

  uint32_t primask = osal_irq_save();
  port->tx_busy = 0U;
  port->tx_inflight_len = 0U;
  port->tx_ring.readIdx = port->tx_ring.writeIdx;
  osal_irq_restore(primask);
}

void comm_core_poll(uint32_t port_mask) {
  if (s_ports == NULL || s_port_count == 0U) {
    return;
  }

  uint32_t pending_mask = 0U;

  for (uint16_t i = 0U; i < s_port_count; i++) {
    comm_port_t *port = &s_ports[i];

    /* 串口硬件错误自愈在任务上下文执行，避免在 ISR 内直接重启 DMA 引起竞态 */
    if (port->rx_err_req != 0U) {
      port->rx_err_req = 0U;
      if (port->bus_type == COMM_BUS_UART_DMA && port->hw != NULL) {
        port->last_dma_pos = 0U;
        USART_RecoverDma(port->hw, port->rx_dma_buf, port->rx_dma_cap);
      }
    }

    if (port->proto != NULL && port->proto->parse != NULL &&
        (((port_mask & (1UL << i)) != 0UL) ||
         RingBuffer_Count(&port->rx_ring) > 0U)) {
      uint16_t frames = 0U;
      uint16_t bytes = 0U;

      while (frames < COMM_MAX_FRAMES_PER_POLL &&
             bytes < COMM_MAX_BYTES_PER_POLL) {
        uint32_t count = RingBuffer_Count(&port->rx_ring);
        if (count == 0U) {
          break;
        }

        uint16_t avail = (count > COMM_RX_SCRATCH_SIZE)
                             ? (uint16_t)COMM_RX_SCRATCH_SIZE
                             : (uint16_t)count;
        if (RingBuffer_Peek(&port->rx_ring, s_scratch, avail) != RB_OK) {
          break;
        }

        uint16_t consumed = 0U;
        comm_parse_ret_t ret =
            port->proto->parse(port, s_scratch, avail, &consumed);

        if (ret == COMM_PARSE_OK) {
          if (consumed == 0U || consumed > avail) {
            consumed = 1U;
          }
          RingBuffer_Skip(&port->rx_ring, consumed);
          port->rx_frames++;
          port->last_rx_ms = osal_time_ms();
          port->online_rx_ping = 1U;
          port->rx_online = 1U;
          frames++;
          bytes = (uint16_t)(bytes + consumed);
        } else if (ret == COMM_PARSE_INVALID) {
          uint16_t skip = (consumed > 0U && consumed <= avail) ? consumed : 1U;
          RingBuffer_Skip(&port->rx_ring, skip);
          port->rx_drop_bytes += skip;
          bytes = (uint16_t)(bytes + skip);
        } else {
          break;
        }
      }

      if (RingBuffer_Count(&port->rx_ring) > 0U &&
          (frames >= COMM_MAX_FRAMES_PER_POLL ||
           bytes >= COMM_MAX_BYTES_PER_POLL)) {
        pending_mask |= (1UL << i);
      }
    }

    if (port->bus_type == COMM_BUS_USB_CDC && port->usb_rx_paused != 0U) {
      comm_core_usb_resume_rx(port);
    }

    /* 兜底续发：若此前因 HAL_BUSY/USB_Send 占用/错误恢复暂缓了 TX，在此补触发 */
    if (port->tx_ring_mem != NULL && port->tx_busy == 0U &&
        RingBuffer_Count(&port->tx_ring) > 0U) {
      uint32_t primask = osal_irq_save();
      (void)comm_core_try_kick_tx_locked(port);
      osal_irq_restore(primask);
    }
  }

  /* 本轮受单口配额限制仍有余量时，补置标志并让出 CPU 给同级 Remote_Rx_Task */
  if (pending_mask != 0UL) {
    osal_comm_notify_self(pending_mask);
  }
}

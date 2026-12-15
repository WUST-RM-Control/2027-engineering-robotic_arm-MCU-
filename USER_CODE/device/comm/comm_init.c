#include "comm_init.h"
#include "comm_proto_imagelink.h"
#include "comm_proto_referee.h"
#include "comm_proto_sbus.h"
#include "usart.h"
#include "usb_device.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

/* 硬件 DMA 循环接收缓冲（Stage 2 全串口保持开启 HT+TC+IDLE 流式搬运） */
static uint8_t s_uart1_dma_buf[64];
static uint8_t s_uart2_dma_buf[256];
static uint8_t s_uart3_dma_buf[256];
static uint8_t s_uart4_dma_buf[128];
static uint8_t s_uart5_dma_buf[256];

/* 软件 RX 环形缓冲（长度必须为 2 的幂） */
static uint8_t s_uart1_rx_ring[128];
static uint8_t s_uart2_rx_ring[512];
static uint8_t s_uart3_rx_ring[512];
static uint8_t s_uart4_rx_ring[256];
static uint8_t s_uart5_rx_ring[512];
static uint8_t s_usb_rx_ring[2048];

/* 软件 TX 环形缓冲（长度必须为 2 的幂；只收不发端口保持 NULL 省 RAM） */
static uint8_t s_uart2_tx_ring[256];
static uint8_t s_uart3_tx_ring[256];
static uint8_t s_uart4_tx_ring[256];
static uint8_t s_uart5_tx_ring[512];
static uint8_t s_usb_tx_ring[1024];

/* Phase 0 占位策略：板级串口分配暂不绑定业务端口（hw/rx_dma 保持 NULL，USART_Init 自动跳过启动），
 * USB 口对齐 H723 实际生成的 hUsbDeviceHS。 */
comm_port_t g_comm_ports[COMM_PORT_COUNT] = {
    [COMM_PORT_UART1_SBUS] =
        {
            .name = "uart1_sbus",
            .bus_type = COMM_BUS_UART_DMA,
            .hw = NULL,
            .rx_dma = NULL,
            .rx_dma_buf = s_uart1_dma_buf,
            .rx_dma_cap = (uint16_t)sizeof(s_uart1_dma_buf),
            .rx_ring_mem = s_uart1_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_uart1_rx_ring),
            .tx_ring_mem = NULL,
            .tx_ring_size = 0U,
            .proto = &g_proto_sbus,
        },
    [COMM_PORT_UART2_RS485_2] =
        {
            .name = "uart2_rs485_2",
            .bus_type = COMM_BUS_UART_DMA,
            .hw = NULL,
            .rx_dma = NULL,
            .rx_dma_buf = s_uart2_dma_buf,
            .rx_dma_cap = (uint16_t)sizeof(s_uart2_dma_buf),
            .rx_ring_mem = s_uart2_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_uart2_rx_ring),
            .tx_ring_mem = s_uart2_tx_ring,
            .tx_ring_size = (uint16_t)sizeof(s_uart2_tx_ring),
            .proto = NULL, /* 阶段 4 挂载板间协议 */
        },
    [COMM_PORT_UART3_RS485_1] =
        {
            .name = "uart3_rs485_1",
            .bus_type = COMM_BUS_UART_DMA,
            .hw = NULL,
            .rx_dma = NULL,
            .rx_dma_buf = s_uart3_dma_buf,
            .rx_dma_cap = (uint16_t)sizeof(s_uart3_dma_buf),
            .rx_ring_mem = s_uart3_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_uart3_rx_ring),
            .tx_ring_mem = s_uart3_tx_ring,
            .tx_ring_size = (uint16_t)sizeof(s_uart3_tx_ring),
            .proto = NULL, /* 阶段 4 挂载板间协议 */
        },
    [COMM_PORT_UART4_IMAGELINK] =
        {
            .name = "uart4_imagelink",
            .bus_type = COMM_BUS_UART_DMA,
            .hw = NULL,
            .rx_dma = NULL,
            .rx_dma_buf = s_uart4_dma_buf,
            .rx_dma_cap = (uint16_t)sizeof(s_uart4_dma_buf),
            .rx_ring_mem = s_uart4_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_uart4_rx_ring),
            .tx_ring_mem = s_uart4_tx_ring,
            .tx_ring_size = (uint16_t)sizeof(s_uart4_tx_ring),
            .proto = &g_proto_imagelink,
        },
    [COMM_PORT_UART5_REFEREE] =
        {
            .name = "uart5_referee",
            .bus_type = COMM_BUS_UART_DMA,
            .hw = NULL,
            .rx_dma = NULL,
            .rx_dma_buf = s_uart5_dma_buf,
            .rx_dma_cap = (uint16_t)sizeof(s_uart5_dma_buf),
            .rx_ring_mem = s_uart5_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_uart5_rx_ring),
            .tx_ring_mem = s_uart5_tx_ring,
            .tx_ring_size = (uint16_t)sizeof(s_uart5_tx_ring),
            .proto = &g_proto_referee,
        },
    [COMM_PORT_USB] =
        {
            .name = "usb_pc",
            .bus_type = COMM_BUS_USB_CDC,
            .hw = &hUsbDeviceHS,
            .rx_dma = NULL,
            .rx_dma_buf = NULL,
            .rx_dma_cap = 0U,
            .rx_ring_mem = s_usb_rx_ring,
            .rx_ring_size = (uint16_t)sizeof(s_usb_rx_ring),
            .tx_ring_mem = s_usb_tx_ring,
            .tx_ring_size = (uint16_t)sizeof(s_usb_tx_ring),
            .proto = NULL, /* 阶段 4 挂载上位机协议 */
        },
};

static uint8_t s_comm_initialized = 0U;

int comm_init(void) {
  if (s_comm_initialized != 0U) {
    return 0;
  }
  if (comm_core_register_ports(g_comm_ports, COMM_PORT_COUNT) != 0) {
    return -1;
  }
  s_comm_initialized = 1U;
  return 0;
}

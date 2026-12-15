#ifndef __COMM_CORE_H__
#define __COMM_CORE_H__

#include "RingBuffer.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define COMM_PORT_MAX 8U
#define COMM_RX_SCRATCH_SIZE 512U
#define COMM_MAX_FRAMES_PER_POLL 8U
#define COMM_MAX_BYTES_PER_POLL 512U

/* 流式解包状态码 */
typedef enum {
  COMM_PARSE_OK = 0,        /* 成功解出 1 帧并提交业务数据，*consumed 为帧总字节数 */
  COMM_PARSE_NEED_MORE = 1, /* 字节不足一帧或半包，保留缓冲等待后续数据 */
  COMM_PARSE_INVALID = 2,   /* 帧头或校验失败，跳过 *consumed(默认 1) 字节重同步 */
} comm_parse_ret_t;

struct comm_port_t;

/* 协议描述结构体：各协议文件导出 const 实例，在 comm_init.c 查表绑定 */
typedef struct {
  const char *name;
  comm_parse_ret_t (*parse)(struct comm_port_t *port, const uint8_t *buf,
                            uint16_t len, uint16_t *consumed);
  void (*on_init)(struct comm_port_t *port);
  void (*on_timeout)(struct comm_port_t *port);
} comm_protocol_t;

/* 底层物理传输类型 */
typedef enum {
  COMM_BUS_UART_DMA = 0, /* UART + DMA_CIRCULAR + IDLE/HT/TC */
  COMM_BUS_USB_CDC = 1,  /* USB FS CDC VCP */
} comm_bus_type_t;

/* 物理端口描述符：每个串口 / USB 口独占一个实例 */
typedef struct comm_port_t {
  /*--- 1. 板级静态配置（comm_init.c 填入） ---*/
  const char *name;
  comm_bus_type_t bus_type;
  void *hw;
  void *rx_dma;

  uint8_t *rx_dma_buf;
  uint16_t rx_dma_cap;

  uint8_t *rx_ring_mem;
  uint16_t rx_ring_size;

  uint8_t *tx_ring_mem;
  uint16_t tx_ring_size;

  const comm_protocol_t *proto;
  uint16_t rx_timeout_ms; /* 接收超时阈值 [ms]（0 表示使用默认 500 ms） */

  /*--- 2. 框架运行态（comm_core 初始化并维护） ---*/
  uint8_t port_idx;
  uint16_t last_dma_pos;
  RingBuffer_t rx_ring;
  RingBuffer_t tx_ring;
  volatile uint8_t tx_busy;
  uint16_t tx_inflight_len;
  volatile uint8_t rx_err_req;
  volatile uint8_t usb_rx_paused;
  volatile uint8_t online_rx_ping; /* 供 error_core 一次性消费的帧在线心跳 */
  volatile uint8_t rx_online;      /* 持续通信在线状态标志 */

  /*--- 3. 诊断统计（调试器直接观察） ---*/
  uint32_t rx_bytes;
  uint32_t rx_frames;
  uint32_t rx_drop_bytes;
  uint32_t rx_ring_overflow;
  uint32_t hw_err_count;
  uint32_t tx_bytes;
  uint32_t tx_ring_overflow;
  uint32_t last_rx_ms;
} comm_port_t;

/* 注册端口表并初始化所有 RingBuffer 与协议钩子（成功返回 0，参数非法返回 -1） */
int comm_core_register_ports(comm_port_t *ports, uint16_t count);

/* 返回已注册端口组成的任务通知位掩码 */
uint32_t comm_core_all_ports_mask(void);

/* 端口表只读访问（供 HAL 启动/遍历串口） */
uint16_t comm_core_port_count(void);
comm_port_t *comm_core_port_get(uint16_t idx);
comm_port_t *comm_find_port_by_hw(const void *hw);

/* ISR 写入端口 rx_ring 并按需唤醒解包任务 */
void comm_core_rx_push_from_isr(comm_port_t *port, const uint8_t *data,
                                uint16_t len);

/* ISR 上报串口硬件错误，交由任务上下文安全重启 DMA */
void comm_core_report_error_from_isr(comm_port_t *port);

/* 非阻塞发送入队（必要时立即触发首段 DMA/USB 发送，成功返回 0，失败返回 -1） */
int comm_send(comm_port_t *port, const uint8_t *data, uint16_t len);

/* ISR 发送完成回调：跳过已发片段并链式续发 tx_ring 下一段连续数据 */
void comm_core_on_tx_cplt_from_isr(comm_port_t *port);

/* ISR 发送异常恢复：清理在途标志并丢弃异常切片，防止 TX 状态锁死 */
void comm_core_on_tx_error_from_isr(comm_port_t *port);

/* 复位端口发送状态并清空 tx_ring（用于 USB 重枚举等链路重置场景） */
void comm_core_reset_tx(comm_port_t *port);

/* 解包任务唤醒后执行流式拆帧、异常恢复与 USB 背压重臂 */
void comm_core_poll(uint32_t port_mask);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_CORE_H__ */

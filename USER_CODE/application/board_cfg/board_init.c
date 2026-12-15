/**
 * @file    board_init.c
 * @brief   板级装配中心：集中完成设备注册、CAN RX 路由绑定、错误监控节点挂载
 */
#include "board_init.h"
#include "Buzzer_init.h"
#include "CAN_Driver.h"
#include "Key.h"
#include "USB_Driver.h"
#include "board_hardware.h"
#include "comm_core.h"
#include "comm_init.h"
#include "error_core.h"
#include "motor_core.h"
#include "motor_init.h"
#include <stddef.h>

/* Error_Check_Task 固定 200 Hz (5 ms/tick) 轮询 error_core */
#define BOARD_ERR_POLL_PERIOD_MS 5U
#define BOARD_COMM_TIMEOUT_DEFAULT_MS 500U

/*===|==================== 一、CAN RX 分发回调 ====================|===*/

static void board_motor_can_rx(FDCAN_HandleTypeDef *hfdcan, uint16_t std_id,
                               const uint8_t *data, void *user_ctx) {
  (void)user_ctx;
  (void)motor_receive(hfdcan, std_id, data);
}

/*===|==================== 二、错误监控节点适配器 ====================|===*/

static int board_motor_err_on_lost(error_ctx_t *ctx, uint8_t notify_ready) {
  if (ctx == NULL || ctx->user_ctx == NULL) {
    return 1;
  }
  motor_device_t *dev = (motor_device_t *)ctx->user_ctx;
  if (dev->ops != NULL && dev->ops->on_lost != NULL) {
    return dev->ops->on_lost(dev, notify_ready);
  }
  dev->data.If_Online = 0U;
  return 1;
}

static int board_motor_err_recover(error_ctx_t *ctx) {
  if (ctx == NULL || ctx->user_ctx == NULL) {
    return 1;
  }
  motor_device_t *dev = (motor_device_t *)ctx->user_ctx;
  return motor_recover(dev) != 0;
}

static const error_ops_t s_board_motor_err_ops = {
    .on_lost = board_motor_err_on_lost,
    .recover = board_motor_err_recover,
    .on_recovered = NULL,
};

static int board_comm_err_on_lost(error_ctx_t *ctx, uint8_t notify_ready) {
  (void)notify_ready;
  if (ctx == NULL || ctx->user_ctx == NULL) {
    return 1;
  }
  comm_port_t *port = (comm_port_t *)ctx->user_ctx;
  port->rx_online = 0U;
  if (port->proto != NULL && port->proto->on_timeout != NULL) {
    port->proto->on_timeout(port);
  }
  return 1;
}

static const error_ops_t s_board_comm_err_ops = {
    .on_lost = board_comm_err_on_lost,
    .recover = NULL, /* 通信链路为被动接收超时节点，有新帧自动恢复 ERR_NORMAL */
    .on_recovered = NULL,
};

static void board_register_error_nodes(void) {
  /* 1. 注册全部已装配电机（含夹爪等受控关节电机） */
  uint16_t motor_cnt = motor_device_count();
  for (uint16_t i = 0U; i < motor_cnt; i++) {
    motor_device_t *dev = motor_device_get(i);
    if (dev == NULL) {
      continue;
    }
    uint16_t limit =
        (dev->driver != NULL && dev->driver->err_lost_limit != 0U)
            ? dev->driver->err_lost_limit
            : ERROR_COUNT_LIMIT_DEFAULT;
    error_node_cfg_t cfg = {
        .name = dev->name,
        .if_online = &dev->online_rx_ping,
        .counter_limit = limit,
        .ops = &s_board_motor_err_ops,
        .user_ctx = dev,
    };
    (void)error_core_register(&cfg);
  }

  /* 2. 注册已绑定物理硬件且配置协议的通信端口超时监控节点 */
  uint16_t port_cnt = comm_core_port_count();
  for (uint16_t i = 0U; i < port_cnt; i++) {
    comm_port_t *port = comm_core_port_get(i);
    if (port == NULL || port->hw == NULL || port->proto == NULL) {
      continue;
    }
    uint16_t timeout_ms = (port->rx_timeout_ms > 0U)
                              ? port->rx_timeout_ms
                              : BOARD_COMM_TIMEOUT_DEFAULT_MS;
    uint16_t limit = (uint16_t)(timeout_ms / BOARD_ERR_POLL_PERIOD_MS);
    if (limit == 0U) {
      limit = 1U;
    }
    error_node_cfg_t cfg = {
        .name = port->name,
        .if_online = &port->online_rx_ping,
        .counter_limit = limit,
        .ops = &s_board_comm_err_ops,
        .user_ctx = port,
    };
    (void)error_core_register(&cfg);
  }

#if BOARD_ENABLE_SUPERCAP
  /* 超电节点接入槽位：SuperCap_Driver.c 纳入构建后注册 CAN RX 与 error_core_register() */
#endif

#if BOARD_ENABLE_IMU
  /* IMU 节点接入槽位：Bmi088/ 与 INS.c 纳入构建后在此注册 error_core_register() */
#endif
}

/*===|==================== 三、公共初始化与诊断输出桥接 ====================|===*/

int board_init(void) {
  int rc = 0;

  /* 1. 初始化通用错误监控框架 */
  (void)error_core_init();

  /* 2. 电机框架：注册驱动 -> 注册设备 -> 匹配 probe -> 重建 O(1) RX 查找表 -> 自动分组 */
  if (motor_init() != 0) {
    rc = -1;
  }

  /* 3. 注册 CAN RX 分发回调（超电与外置 IMU 移植完成后在此追加注册） */
  if (CAN_RegisterRxHandler(board_motor_can_rx, NULL) != 0) {
    rc = -1;
  }

  /* 4. 通信框架：注册端口表并绑定 UART/USB HAL 回调（必须早于 USART_Init 与 MX_USB_DEVICE_Init） */
  if (comm_init() != 0) {
    rc = -1;
  }

  /* 5. 将已激活的电机、通信端口及外设节点统一挂载到 error_core */
  board_register_error_nodes();

  /* 6. 板载按键与蜂鸣器（使用 board_hardware.h 映射） */
  Key_BindPin(BOARD_KEY_GPIO_PORT, BOARD_KEY_GPIO_PIN);
  Key_Init();

  Buzzer_BindTimer(&BOARD_BUZZER_TIM, BOARD_BUZZER_TIM_CHANNEL,
                   BOARD_BUZZER_TIM_CLK_HZ);
  Buzzer_Init();
  Buzzer_Set_SoundEffect(Buzzer_SoundEffect_SystemStart);

  return rc;
}

uint8_t board_diag_usb_output(const uint8_t *data, uint16_t len,
                              void *user_ctx) {
  (void)user_ctx;
  if (data == NULL || len == 0U) {
    return 1U;
  }
  return USB_Send((uint8_t *)(uintptr_t)data, len);
}

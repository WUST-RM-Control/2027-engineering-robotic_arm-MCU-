/**
 * @file    board_init.h
 * @brief   板级统一初始化与外设回调/错误监控装配入口声明
 */
#ifndef __BOARD_INIT_H__
#define __BOARD_INIT_H__

#include <stdint.h>

/**
 * @brief 集中完成电机表、CAN RX 路由、通信端口表、错误监控节点与人机外设初始化
 * @note  纯非阻塞，必须在 Start_Task 开启通信外设中断前调用
 * @return 0 成功，非 0 表示存在未完成装配的子系统（按需观察调试）
 */
int board_init(void);

/**
 * @brief 供 srv/diag 与 srv/bench 注册的通用 USB 字节流输出适配函数
 * @return 0 表示已接收发送，非 0 表示 USB 忙或未枚举
 */
uint8_t board_diag_usb_output(const uint8_t *data, uint16_t len,
                              void *user_ctx);

#endif /* __BOARD_INIT_H__ */

/**
 * @file    board_hardware.h
 * @brief   板级外设资源与 CAN/UART/TIM/GPIO 映射中心（对齐 Core/Inc/main.h 与 usart.h）
 *
 * @note    改硬件引脚、外设句柄或 CAN ID 时仅修改本文件与 board_init.c，
 *          禁止在 device/ 或 srv/ 中硬编码板级引脚宏。
 */
#ifndef __BOARD_HARDWARE_H__
#define __BOARD_HARDWARE_H__

#include "fdcan.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

/*===| 可选业务/外设装配开关（当前按阶段保持关闭，待对应模块完成 H723 移植后启用） |===*/
#define BOARD_ENABLE_IMU 0U
#define BOARD_ENABLE_SUPERCAP 0U
#define BOARD_ENABLE_ROBO_CONTROL 0U
#define BOARD_ENABLE_ARM_CTRL 0U

/*===| 板载电源与用户按键 GPIO（对齐 Core/Inc/main.h） |===*/
#define BOARD_POWER_24V_1_PORT POWER_24V_1_GPIO_Port
#define BOARD_POWER_24V_1_PIN POWER_24V_1_Pin
#define BOARD_POWER_24V_2_PORT POWER_24V_2_GPIO_Port
#define BOARD_POWER_24V_2_PIN POWER_24V_2_Pin
#define BOARD_POWER_5V_PORT POWER_5V_GPIO_Port
#define BOARD_POWER_5V_PIN POWER_5V_Pin

#define BOARD_KEY_GPIO_PORT USER_Key_GPIO_Port
#define BOARD_KEY_GPIO_PIN USER_Key_Pin

/*===| 蜂鸣器 PWM 定时器（TIM12 CH2，APB1 定时器时钟 275 MHz） |===*/
#define BOARD_BUZZER_TIM htim12
#define BOARD_BUZZER_TIM_CHANNEL TIM_CHANNEL_2
#define BOARD_BUZZER_TIM_CLK_HZ 275000000UL

/*===| IMU (BMI088) SPI2 与引脚（对齐 Core/Inc/main.h & Core/Src/spi.c） |===*/
#define BOARD_IMU_SPI hspi2
#define BOARD_IMU_ACC_CS_PORT ACC_CS_GPIO_Port
#define BOARD_IMU_ACC_CS_PIN ACC_CS_Pin
#define BOARD_IMU_GYRO_CS_PORT GYRO_CS_GPIO_Port
#define BOARD_IMU_GYRO_CS_PIN GYRO_CS_Pin
#define BOARD_IMU_ACC_INT_PORT ACC_INT_GPIO_Port
#define BOARD_IMU_ACC_INT_PIN ACC_INT_Pin
#define BOARD_IMU_GYRO_INT_PORT GYRO_INT_GPIO_Port
#define BOARD_IMU_GYRO_INT_PIN GYRO_INT_Pin

/*===| LCD (SPI1) 与状态灯 (SPI6)（对齐 Core/Inc/main.h & Core/Src/spi.c） |===*/
#define BOARD_LCD_SPI hspi1
#define BOARD_LCD_CS_PORT LCD_CS_GPIO_Port
#define BOARD_LCD_CS_PIN LCD_CS_Pin
#define BOARD_LCD_BLK_PORT LCD_BLK_GPIO_Port
#define BOARD_LCD_BLK_PIN LCD_BLK_Pin
#define BOARD_LCD_RES_PORT LCD_RES_GPIO_Port
#define BOARD_LCD_RES_PIN LCD_RES_Pin
#define BOARD_LCD_DC_PORT LCD_DC_GPIO_Port
#define BOARD_LCD_DC_PIN LCD_DC_Pin
#define BOARD_LED_SPI hspi6

/*===| CubeMX 已启用的 UART 物理句柄清单（H723 实际启用 huart1/2/3/5/7/10，无 huart4） |===*/
/* 当前串口硬件绑定策略：保持运行期 hw/rx_dma 置空（NULL），待联调阶段在此映射对应物理口：
 *   - 建议参考：huart5 (100000 bps, 9B, EVEN) -> SBUS 遥控接收机
 *   - 建议参考：huart2 / huart3 (4000000 bps RS485) -> 扩展 RS485 总线
 *   - 建议参考：huart1 / huart7 / huart10 (921600 bps) -> 图传/裁判/调试串口 */
#define BOARD_UART1_HANDLE (&huart1)
#define BOARD_UART2_HANDLE (&huart2)
#define BOARD_UART3_HANDLE (&huart3)
#define BOARD_UART5_HANDLE (&huart5)
#define BOARD_UART7_HANDLE (&huart7)
#define BOARD_UART10_HANDLE (&huart10)

/*===| FDCAN 总线与板载设备 CAN ID 映射 |===*/
#define BOARD_CHASSIS_MOTOR_CAN hfdcan1
#define BOARD_CHASSIS_MOTOR_TX_ID 0x200U
#define BOARD_CHASSIS_MOTOR1_RX_ID 0x201U
#define BOARD_CHASSIS_MOTOR2_RX_ID 0x202U
#define BOARD_CHASSIS_MOTOR3_RX_ID 0x203U
#define BOARD_CHASSIS_MOTOR4_RX_ID 0x204U

#define BOARD_GIMBAL_PITCH_CAN hfdcan3
#define BOARD_GIMBAL_PITCH_TX_ID 0x1FEU
#define BOARD_GIMBAL_PITCH_RX_ID 0x206U

#define BOARD_GIMBAL_YAW_CAN hfdcan2
#define BOARD_GIMBAL_YAW_TX_ID 0x3FEU
#define BOARD_GIMBAL_YAW_RX_ID 0x301U

#define BOARD_SHOOT_FRIC_FIRST_CAN hfdcan3
#define BOARD_SHOOT_FRIC_FIRST_TX_ID 0x200U
#define BOARD_SHOOT_FRIC_FIRST_R_RX_ID 0x201U
#define BOARD_SHOOT_FRIC_FIRST_L_RX_ID 0x202U
#define BOARD_SHOOT_FRIC_FIRST_M_RX_ID 0x203U

#define BOARD_SHOOT_FRIC_SECOND_CAN hfdcan3
#define BOARD_SHOOT_FRIC_SECOND_TX_ID 0x1FFU
#define BOARD_SHOOT_FRIC_SECOND_R_RX_ID 0x206U
#define BOARD_SHOOT_FRIC_SECOND_L_RX_ID 0x207U
#define BOARD_SHOOT_FRIC_SECOND_M_RX_ID 0x208U

#define BOARD_SHOOT_TRIGGER_CAN hfdcan2
#define BOARD_SHOOT_TRIGGER_TX_ID 0x200U
#define BOARD_SHOOT_TRIGGER_RX_ID 0x204U

#define BOARD_SUPERCAP_CAN hfdcan1
#define BOARD_SUPERCAP_TX_ID 0x030U
#define BOARD_SUPERCAP_RX_ID 0x031U

#define BOARD_IMU_CAN hfdcan3
#define BOARD_IMU_TX_ID 0x001U
#define BOARD_IMU_RX_ID 0x002U

#endif /* __BOARD_HARDWARE_H__ */

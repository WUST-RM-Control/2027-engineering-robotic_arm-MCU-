#include "USART_Driver.h"
#include "stm32g4xx_hal.h"

/* HAL weak 回调统一放在 OBJECT 库 USER_CODE/int，避免放进 STATIC 库时被 --gc-sections 裁掉 */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
  USART_RxEventHandler_FromISR(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
  USART_TxCpltHandler_FromISR(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  USART_ErrorHandler_FromISR(huart);
}

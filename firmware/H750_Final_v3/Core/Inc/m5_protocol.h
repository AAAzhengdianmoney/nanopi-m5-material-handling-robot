#ifndef M5_PROTOCOL_H
#define M5_PROTOCOL_H

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

void m5_protocol_init(UART_HandleTypeDef *huart);
void m5_protocol_update(void);

/* 由 HAL_UART_RxCpltCallback 调用 */
void HAL_UART_RxCpltCallback_M5(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
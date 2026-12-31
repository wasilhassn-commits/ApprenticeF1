#ifndef UART_TX_H
#define UART_TX_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void UART_SendBytes(UART_HandleTypeDef* huart, const uint8_t* data, uint16_t len);

#endif /* UART_TX_H */
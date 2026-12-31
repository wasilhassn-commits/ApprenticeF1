#ifndef GPIO_EXT_H
#define GPIO_EXT_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void    GPIOExt_SetPin(GPIO_TypeDef* port, uint16_t pin_mask);
void    GPIOExt_ClearPin(GPIO_TypeDef* port, uint16_t pin_mask);
void    GPIOExt_TogglePin(GPIO_TypeDef* port, uint16_t pin_mask);
uint8_t GPIOExt_ReadPin(GPIO_TypeDef* port, uint16_t pin_mask);

#endif /* GPIO_EXT_H */
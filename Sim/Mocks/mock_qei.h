#ifndef MOCK_QEI_H
#define MOCK_QEI_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void     MockQEI_Reset(void);
void     MockQEI_SetCount(const TIM_TypeDef* tim, uint16_t count);
uint16_t MockQEI_GetCount(const TIM_TypeDef* tim);

#endif /* MOCK_QEI_H */
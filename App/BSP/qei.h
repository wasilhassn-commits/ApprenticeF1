#ifndef QEI_H
#define QEI_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void     QEI_Init(TIM_HandleTypeDef* htim);
uint16_t QEI_GetCount(TIM_HandleTypeDef* htim);

#endif /* QEI_H */
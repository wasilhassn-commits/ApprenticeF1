#ifndef MOCK_QEI_SYNC_H
#define MOCK_QEI_SYNC_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

void TestQEI_Reset(void);
void TestQEI_SetCount(const TIM_TypeDef* tim, uint16_t count);

#endif /* MOCK_QEI_SYNC_H */
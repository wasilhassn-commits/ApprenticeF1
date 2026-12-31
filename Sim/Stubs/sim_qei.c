#include "qei.h"
#include "mock_qei.h"

void QEI_Init(TIM_HandleTypeDef* htim) {
    if (!htim || !htim->Instance) return;
    MockQEI_SetCount(htim->Instance, 0U);
}

uint16_t QEI_GetCount(TIM_HandleTypeDef* htim) {
    if (!htim || !htim->Instance) return 0U;
    return MockQEI_GetCount(htim->Instance);
}
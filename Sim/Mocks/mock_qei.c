#include "mock_qei.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define MOCK_QEI_TIM_COUNT 4U

static uint16_t s_counts[MOCK_QEI_TIM_COUNT];

static int tim_idx(const TIM_TypeDef* tim) {
    for (uint8_t i = 0U; i < MOCK_QEI_TIM_COUNT; ++i) {
        if (tim == &mock_tim_ports[i]) {
            return (int)i;
        }
    }
    return -1;
}

void MockQEI_Reset(void) {
    taskENTER_CRITICAL();
    memset(s_counts, 0, sizeof(s_counts));
    taskEXIT_CRITICAL();
}

void MockQEI_SetCount(const TIM_TypeDef* tim, uint16_t count) {
    int idx = tim_idx(tim);
    if (idx < 0) return;
    taskENTER_CRITICAL();
    s_counts[idx] = count;
    taskEXIT_CRITICAL();
}

uint16_t MockQEI_GetCount(const TIM_TypeDef* tim) {
    int idx = tim_idx(tim);
    if (idx < 0) return 0U;
    taskENTER_CRITICAL();
    uint16_t val = s_counts[idx];
    taskEXIT_CRITICAL();
    return val;
}
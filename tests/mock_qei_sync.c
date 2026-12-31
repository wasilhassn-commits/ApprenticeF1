/* tests/mock_qei_sync.c */
#include "mock_qei_sync.h"
#include "qei.h"
#include <string.h>

TIM_TypeDef mock_tim_ports[4];
static uint16_t s_counts[4];

static int tim_idx(const TIM_TypeDef* tim) {
    for (int i = 0; i < 4; ++i) {
        if (tim == &mock_tim_ports[i]) return i;
    }
    return -1;
}

void TestQEI_Reset(void) {
    memset(s_counts, 0, sizeof(s_counts));
}

void TestQEI_SetCount(const TIM_TypeDef* tim, uint16_t count) {
    int idx = tim_idx(tim);
    if (idx >= 0) s_counts[idx] = count;
}

void QEI_Init(TIM_HandleTypeDef* htim) {
    if (!htim || !htim->Instance) return;
    TestQEI_SetCount(htim->Instance, 0U);
}

uint16_t QEI_GetCount(TIM_HandleTypeDef* htim) {
    if (!htim || !htim->Instance) return 0U;
    int idx = tim_idx(htim->Instance);
    return (idx >= 0) ? s_counts[idx] : 0U;
}
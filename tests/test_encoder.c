#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "encoder.h"
#include "mock_qei_sync.h"

extern TIM_TypeDef mock_tim_ports[4];

static int approx_eq(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

static TIM_HandleTypeDef make_mock_htim(void)
{
    TIM_HandleTypeDef htim = {0};
    htim.Instance = &mock_tim_ports[0];
    return htim;
}

static void test_forward_wraparound(void)
{
    TestQEI_Reset();
    TIM_HandleTypeDef htim = make_mock_htim();
    Encoder_t enc = {0};

    TestQEI_SetCount(htim.Instance, 65530U);
    assert(Encoder_Init(&enc, &htim) == ENCODER_OK);

    TestQEI_SetCount(htim.Instance, 10U);
    assert(Encoder_Update(&enc, 0.01f) == ENCODER_OK);

    assert(enc.total_counts == 16);
    assert(approx_eq(enc.angle_deg, 16.0f * ENCODER_DEG_PER_COUNT, 1e-3f));
    assert(approx_eq(enc.omega_deg_s, (16.0f * ENCODER_DEG_PER_COUNT) / 0.01f, 1e-2f));
}

static void test_backward_wraparound(void)
{
    TestQEI_Reset();
    TIM_HandleTypeDef htim = make_mock_htim();
    Encoder_t enc = {0};

    TestQEI_SetCount(htim.Instance, 10U);
    assert(Encoder_Init(&enc, &htim) == ENCODER_OK);

    TestQEI_SetCount(htim.Instance, 65530U);
    assert(Encoder_Update(&enc, 0.01f) == ENCODER_OK);

    assert(enc.total_counts == -16);
    assert(approx_eq(enc.angle_deg, -16.0f * ENCODER_DEG_PER_COUNT, 1e-3f));
    assert(approx_eq(enc.omega_deg_s, (-16.0f * ENCODER_DEG_PER_COUNT) / 0.01f, 1e-2f));
}

static void test_multi_turn_and_reset(void)
{
    TestQEI_Reset();
    TIM_HandleTypeDef htim = make_mock_htim();
    Encoder_t enc = {0};

    TestQEI_SetCount(htim.Instance, 0U);
    assert(Encoder_Init(&enc, &htim) == ENCODER_OK);

    TestQEI_SetCount(htim.Instance, 2048U);
    assert(Encoder_Update(&enc, 0.5f) == ENCODER_OK);

    TestQEI_SetCount(htim.Instance, 4096U);
    assert(Encoder_Update(&enc, 0.5f) == ENCODER_OK);

    assert(approx_eq(enc.angle_deg, 360.0f, 1e-3f));
    assert(Encoder_Reset(&enc) == ENCODER_OK);
    assert(enc.total_counts == 0);
    assert(enc.angle_deg == 0.0f);
    assert(enc.omega_deg_s == 0.0f);
}

static void test_invalid_inputs(void)
{
    TestQEI_Reset();
    TIM_HandleTypeDef htim = make_mock_htim();
    Encoder_t enc = {0};

    assert(Encoder_Init(NULL, &htim) == ENCODER_ERR_NULL_PTR);
    assert(Encoder_Init(&enc, NULL) == ENCODER_ERR_NULL_PTR);

    TestQEI_SetCount(htim.Instance, 100U);
    assert(Encoder_Init(&enc, &htim) == ENCODER_OK);

    assert(Encoder_Update(&enc, 0.0f) == ENCODER_ERR_INVALID_DT);
    assert(Encoder_Update(&enc, -0.1f) == ENCODER_ERR_INVALID_DT);
    assert(Encoder_Update(&enc, NAN) == ENCODER_ERR_INVALID_DT);
    assert(Encoder_Update(&enc, INFINITY) == ENCODER_ERR_INVALID_DT);
}

int main(void)
{
    test_forward_wraparound();
    test_backward_wraparound();
    test_multi_turn_and_reset();
    test_invalid_inputs();
    printf("test_encoder: PASS\n");
    return 0;
}

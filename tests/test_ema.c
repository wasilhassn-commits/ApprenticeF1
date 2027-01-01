#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "ema.h"

static int approx_eq(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

static void test_init_validation(void)
{
    EMA_t f = {0};

    assert(EMA_Init(NULL, 0.2f) == EMA_ERR_NULL_PTR);
    assert(EMA_Init(&f, 0.0f) == EMA_ERR_INVALID_ALPHA);
    assert(EMA_Init(&f, -0.5f) == EMA_ERR_INVALID_ALPHA);
    assert(EMA_Init(&f, 1.01f) == EMA_ERR_INVALID_ALPHA);
    assert(EMA_Init(&f, NAN) == EMA_ERR_INVALID_ALPHA);
    assert(EMA_Init(&f, INFINITY) == EMA_ERR_INVALID_ALPHA);
    assert(EMA_Init(&f, -INFINITY) == EMA_ERR_INVALID_ALPHA);

    assert(EMA_Init(&f, 1.0f) == EMA_OK);
    assert(EMA_Init(&f, 0.2f) == EMA_OK);
}

static void test_first_sample_and_step_response(void)
{
    EMA_t f = {0};
    float out = 0.0f;

    assert(EMA_Init(&f, 0.5f) == EMA_OK);

    assert(EMA_Update(&f, 10.0f, &out) == EMA_OK);
    assert(approx_eq(out, 10.0f, 1e-5f));

    assert(EMA_Update(&f, 20.0f, &out) == EMA_OK);
    assert(approx_eq(out, 15.0f, 1e-5f));

    assert(EMA_Update(&f, 20.0f, &out) == EMA_OK);
    assert(approx_eq(out, 17.5f, 1e-5f));

    for (int i = 0; i < 50; ++i) {
        assert(EMA_Update(&f, 20.0f, &out) == EMA_OK);
    }
    assert(approx_eq(out, 20.0f, 1e-4f));
}

static void test_passthrough_alpha_one(void)
{
    EMA_t f = {0};
    float out = 0.0f;

    assert(EMA_Init(&f, 1.0f) == EMA_OK);
    assert(EMA_Update(&f, -3.5f, &out) == EMA_OK);
    assert(approx_eq(out, -3.5f, 1e-5f));

    assert(EMA_Update(&f, 42.0f, &out) == EMA_OK);
    assert(approx_eq(out, 42.0f, 1e-5f));
}

static void test_nan_inf_rejection_preserves_state(void)
{
    EMA_t f = {0};
    float out = 0.0f;

    assert(EMA_Init(&f, 0.25f) == EMA_OK);
    assert(EMA_Update(&f, 100.0f, &out) == EMA_OK);

    assert(EMA_Update(NULL, 10.0f, &out) == EMA_ERR_NULL_PTR);
    assert(EMA_Update(&f, NAN, &out) == EMA_ERR_INVALID_INPUT);
    assert(EMA_Update(&f, INFINITY, &out) == EMA_ERR_INVALID_INPUT);
    assert(EMA_Update(&f, -INFINITY, &out) == EMA_ERR_INVALID_INPUT);

    assert(approx_eq(f.y, 100.0f, 1e-5f));
    assert(approx_eq(out, 100.0f, 1e-5f));
}

static void test_reset_reseeds_next_sample(void)
{
    EMA_t f = {0};
    float out = 0.0f;

    assert(EMA_Init(&f, 0.1f) == EMA_OK);
    assert(EMA_Update(&f, 50.0f, &out) == EMA_OK);

    assert(EMA_Reset(NULL) == EMA_ERR_NULL_PTR);
    assert(EMA_Reset(&f) == EMA_OK);
    assert(!f.initialized);
    assert(approx_eq(f.y, 0.0f, 1e-5f));

    assert(EMA_Update(&f, -25.0f, NULL) == EMA_OK);
    assert(approx_eq(f.y, -25.0f, 1e-5f));
}

int main(void)
{
    test_init_validation();
    test_first_sample_and_step_response();
    test_passthrough_alpha_one();
    test_nan_inf_rejection_preserves_state();
    test_reset_reseeds_next_sample();
    printf("test_ema: PASS\n");
    return 0;
}

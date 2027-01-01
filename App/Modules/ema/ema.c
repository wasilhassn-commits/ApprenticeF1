/**
 * @file    ema.c
 * @brief   Implementation of the first-order EMA low-pass filter.
 */

#include "ema.h"
#include <math.h>
#include <stddef.h>

EMA_Status_t EMA_Init(EMA_t *f, float alpha)
{
    if (f == NULL) {
        return EMA_ERR_NULL_PTR;
    }
    if (!isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return EMA_ERR_INVALID_ALPHA;
    }

    f->alpha       = alpha;
    f->y           = 0.0f;
    f->initialized = false;

    return EMA_OK;
}

EMA_Status_t EMA_Update(EMA_t *f, float x, float *out)
{
    if (f == NULL) {
        return EMA_ERR_NULL_PTR;
    }
    if (!isfinite(x)) {
        return EMA_ERR_INVALID_INPUT;
    }

    if (!f->initialized) {
        f->y           = x;
        f->initialized = true;
    } else {
        f->y = (f->alpha * x) + ((1.0f - f->alpha) * f->y);
    }

    if (out != NULL) {
        *out = f->y;
    }

    return EMA_OK;
}

EMA_Status_t EMA_Reset(EMA_t *f)
{
    if (f == NULL) {
        return EMA_ERR_NULL_PTR;
    }

    f->y           = 0.0f;
    f->initialized = false;

    return EMA_OK;
}

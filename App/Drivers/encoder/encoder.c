#include "encoder.h"
#include <math.h>
#include <stddef.h>

Encoder_Status_t Encoder_Init(Encoder_t *enc, TIM_HandleTypeDef *htim)
{
    if (enc == NULL || htim == NULL) {
        return ENCODER_ERR_NULL_PTR;
    }

    enc->htim            = htim;
    enc->last_raw_counts = (uint16_t)QEI_GetCount(htim); /* match your qei.h API */
    enc->total_counts    = 0;
    enc->angle_deg       = 0.0f;
    enc->omega_deg_s     = 0.0f;
    enc->initialized     = true;

    return ENCODER_OK;
}

Encoder_Status_t Encoder_Update(Encoder_t *enc, float dt_s)
{
    if (enc == NULL || enc->htim == NULL || !enc->initialized) {
        return ENCODER_ERR_NULL_PTR;
    }
    if (!isfinite(dt_s) || dt_s <= 0.0f) {
        return ENCODER_ERR_INVALID_DT;
    }

    uint16_t raw_now = (uint16_t)QEI_GetCount(enc->htim);
    int16_t delta_counts = (int16_t)(raw_now - enc->last_raw_counts);

    enc->last_raw_counts = raw_now;
    enc->total_counts   += (int64_t)delta_counts;

    enc->angle_deg   = (float)enc->total_counts * ENCODER_DEG_PER_COUNT;
    enc->omega_deg_s = ((float)delta_counts * ENCODER_DEG_PER_COUNT) / dt_s;

    return ENCODER_OK;
}

Encoder_Status_t Encoder_Reset(Encoder_t *enc)
{
    if (enc == NULL || enc->htim == NULL || !enc->initialized) {
        return ENCODER_ERR_NULL_PTR;
    }

    enc->last_raw_counts = (uint16_t)QEI_GetCount(enc->htim);
    enc->total_counts    = 0;
    enc->angle_deg       = 0.0f;
    enc->omega_deg_s     = 0.0f;

    return ENCODER_OK;
}
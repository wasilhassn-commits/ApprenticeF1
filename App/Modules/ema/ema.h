/**
 * @file    ema.h
 * @brief   First-order Exponential Moving Average (EMA) low-pass filter.
 *
 * Difference equation:
 *   y[n] = alpha * x[n] + (1.0f - alpha) * y[n - 1]
 * 
 *  * Units: output has the same unit as the input (deg/s in this app);
 * alpha is dimensionless.
 *
 * Precondition: call EMA_Init() successfully before EMA_Update().
 *
 * Overflow assumption: inputs are small enough that the weighted sum stays
 * within float range. No saturation is applied.
 *
 *
 * Behavior:
 *  - Pure C module with no HAL, FreeRTOS, QEI, or encoder dependencies.
 *  - Smoothing factor alpha must be finite and in (0.0f, 1.0f].
 *      - alpha = 1.0f passes input straight through (no smoothing).
 *      - Smaller alpha increases smoothing and phase lag.
 *  - The first valid sample after EMA_Init() or EMA_Reset() seeds y[0] = x[0]
 *    directly to avoid startup ramp bias from zero.
 *  - Non-finite inputs (NaN, +Inf, -Inf) are rejected without corrupting state.
 */

#ifndef APP_MODULES_EMA_H
#define APP_MODULES_EMA_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Return status codes for EMA filter operations. */
typedef enum {
    EMA_OK = 0,               /**< Operation completed successfully. */
    EMA_ERR_NULL_PTR,       /**< NULL filter pointer passed. */
    EMA_ERR_INVALID_ALPHA,    /**< alpha is NaN, Inf, <= 0.0f, or > 1.0f. */
    EMA_ERR_INVALID_INPUT     /**< Input sample x is NaN or Inf (state unchanged). */
} EMA_Status_t;

/** @brief State structure for a single scalar EMA filter instance. */
typedef struct {
    float alpha;       /**< Smoothing factor in (0.0f, 1.0f]. */
    float y;           /**< Current filtered output value. */
    bool  initialized; /**< True after the first valid sample has been processed. */
} EMA_t;

/**
 * @brief Initialize an EMA filter instance with smoothing factor @p alpha.
 *
 * @param[out] f     Pointer to filter state. Must not be NULL.
 * @param[in]  alpha Smoothing factor. Must be finite and in (0.0f, 1.0f].
 *
 * @return EMA_OK on success.
 * @return EMA_ERR_NULL_PTR if @p f is NULL.
 * @return EMA_ERR_INVALID_ALPHA if @p alpha is out of range or non-finite.
 */
EMA_Status_t EMA_Init(EMA_t *f, float alpha);

/**
 * @brief Feed a new sample @p x into the filter and write the filtered output.
 *
 * On the first valid sample after init/reset, output is seeded to @p x directly.
 * If @p x is NaN or Inf, internal state @c f->y is left untouched.
 *
 * @param[in,out] f   Pointer to filter state. Must not be NULL.
 * @param[in]     x   New raw input sample. Must be finite.
 * @param[out]    out Optional pointer to receive the updated filtered value (may be NULL).
 *
 * @return EMA_OK on success.
 * @return EMA_ERR_NULL_PTR if @p f is NULL.
 * @return EMA_ERR_INVALID_INPUT if @p x is NaN or Inf.
 */
EMA_Status_t EMA_Update(EMA_t *f, float x, float *out);

/**
 * @brief Clear filter output history while keeping the configured @c alpha.
 *
 * The next valid call to EMA_Update() will re-seed the output directly.
 *
 * @param[in,out] f Pointer to filter state. Must not be NULL.
 *
 * @return EMA_OK on success.
 * @return EMA_ERR_NULL_PTR if @p f is NULL.
 */
EMA_Status_t EMA_Reset(EMA_t *f);

#ifdef __cplusplus
}
#endif

#endif /* APP_MODULES_EMA_H */
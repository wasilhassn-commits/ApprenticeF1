
#ifndef APP_DRIVERS_ENCODER_H
#define APP_DRIVERS_ENCODER_H

#include <stdint.h>
#include <stdbool.h>
#include "qei.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Quadrature counts per revolution for TIM3 in 4x encoder mode. */
#define ENCODER_CPR           (4096U)

/** @brief Degrees per single quadrature count (360.0f / 4096.0f). */
#define ENCODER_DEG_PER_COUNT (360.0f / (float)ENCODER_CPR)

/** @brief Return status codes for encoder driver operations. */
typedef enum {
    ENCODER_OK = 0,          /**< Operation completed successfully. */
    ENCODER_ERR_NULL_PTR,    /**< NULL pointer passed or encoder not initialized. */
    ENCODER_ERR_INVALID_DT   /**< dt_s is <= 0.0f, NaN, or Inf. */
} Encoder_Status_t;

/**
 * @brief State structure for a single 16-bit quadrature encoder instance.
 *
 * Units:
 *  - angle_deg:   continuous accumulated shaft angle [deg].
 *  - omega_deg_s: instantaneous angular velocity [deg/s].
 *
 * Overflow assumption:
 *  - TIMx->CNT is 16-bit unsigned [0..65535]. Between consecutive calls to
 *    Encoder_Update(), shaft motion must be strictly less than 32768 counts
 *    so signed 16-bit delta subtraction resolves wraparound unambiguously.
 */
typedef struct {
    TIM_HandleTypeDef *htim;  /**< Pointer to HAL timer handle bound to QEI BSP. */
    uint16_t last_raw_counts; /**< Previous raw 16-bit counter sample [0..65535]. */
    int64_t  total_counts;    /**< Continuous signed accumulated counts. */
    float    angle_deg;       /**< Continuous accumulated shaft angle [deg]. */
    float    omega_deg_s;     /**< Instantaneous angular velocity [deg/s]. */
    bool     initialized;     /**< True after Encoder_Init() succeeds. */
} Encoder_t;

/**
 * @brief Initialize an encoder instance and capture its starting hardware count.
 * @pre  @p htim must be initialized and started in quadrature encoder mode via the BSP.
 * @return ENCODER_OK or ENCODER_ERR_NULL_PTR.
 */
Encoder_Status_t Encoder_Init(Encoder_t *enc, TIM_HandleTypeDef *htim);

/**
 * @brief Sample the encoder, resolve 16-bit wraparound, and compute angle and velocity.
 * @pre  Encoder_Init() succeeded on @p enc.
 * @param dt_s Elapsed time since previous call [s]. Must be finite and > 0.0f.
 * @return ENCODER_OK, ENCODER_ERR_NULL_PTR, or ENCODER_ERR_INVALID_DT.
 */
Encoder_Status_t Encoder_Update(Encoder_t *enc, float dt_s);

/**
 * @brief Zero accumulated counts, angle, and velocity while re-syncing to current hardware count.
 * @return ENCODER_OK or ENCODER_ERR_NULL_PTR.
 */
Encoder_Status_t Encoder_Reset(Encoder_t *enc);

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVERS_ENCODER_H */
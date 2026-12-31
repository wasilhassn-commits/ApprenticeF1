#include "sim_plant.h"
#include "mock_gpio.h"
#include "mock_qei.h"
#include "sim_servo.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define PLANT_LIMIT_SWITCH_RAD  1.04719755f  /* +/-60 deg orange markers */
#define PLANT_ENC_CPR           4096.0f
#define PLANT_TWO_PI            6.28318530717958647692f
#define PLANT_MOVING_VEL_RPM    1.0f

#define PLANT_SHOVE_DELTA_RAD   0.17453293f  /* >= 10 deg jump in one lockstep step */
#define PLANT_SHOVE_WINDOW_MS   10000U       /* 10 s between consecutive shoves */
#define PLANT_SHOVE_LIMIT       3U

static uint32_t s_sim_ms        = 0U;
static uint32_t s_last_shove_ms = 0U;
static uint8_t  s_shove_count   = 0U;
static bool     s_has_prev      = false;
static float    s_prev_pos_rad  = 0.0f;
static bool     s_enc_unplugged = false;
static uint8_t  s_dither_phase  = 0U;

void Plant_Init(void) {
    MockGPIO_Reset();
    MockQEI_Reset();
    SimServo_Reset();

    (void)MockGPIO_BindOutput(GPIOC, GPIO_PIN_13, "led_0");   /* green: active */
    (void)MockGPIO_BindOutput(GPIOA, GPIO_PIN_1,  "led_1");   /* red: safety/fault */
    (void)MockGPIO_BindInput(GPIOB,  GPIO_PIN_0,  "btn_0");   /* cycle target */
}

void Plant_Reset(void) {
    SimServo_Reset();
    MockQEI_Reset();
    MockGPIO_SetExternal(GPIOB, GPIO_PIN_1, false);

    s_sim_ms        = 0U;
    s_last_shove_ms = 0U;
    s_shove_count   = 0U;
    s_has_prev      = false;
    s_prev_pos_rad  = 0.0f;
    s_enc_unplugged = false;
    s_dither_phase  = 0U;
}

void Plant_OnStepIn(const SimProto_StepIn_t* in) {
    if (!in) return;

    s_sim_ms += in->ticks;

    if (in->has_in_mask) {
        MockGPIO_ApplyInputMask(in->in_mask & 0x01U);
    }

    if (in->joint_count == 0U || in->joints[0].id != 0U) {
        return;
    }

    float pos_rad = in->joints[0].pos;
    float vel_rpm = in->joints[0].vel;

    /* Physical +/-60 deg limit switch stays alive even if encoder unplugs */
    MockGPIO_SetExternal(GPIOB, GPIO_PIN_1, fabsf(pos_rad) >= PLANT_LIMIT_SWITCH_RAD);

    /* Track repeated hard impacts (shoves) shaking the encoder cable loose */
    if (s_has_prev && fabsf(pos_rad - s_prev_pos_rad) >= PLANT_SHOVE_DELTA_RAD) {
        if (s_shove_count > 0U && (s_sim_ms - s_last_shove_ms) > PLANT_SHOVE_WINDOW_MS) {
            s_shove_count = 0U;
        }
        s_last_shove_ms = s_sim_ms;
        if (++s_shove_count >= PLANT_SHOVE_LIMIT) {
            s_enc_unplugged = true;
        }
    }
    s_has_prev     = true;
    s_prev_pos_rad = pos_rad;

    if (!s_enc_unplugged) {
        static const int32_t k_dither[4] = { 0, 1, 0, -1 };
        int32_t jitter = 0;

        if (fabsf(vel_rpm) > PLANT_MOVING_VEL_RPM) {
            jitter = k_dither[s_dither_phase++ & 0x03U];
        }

        float   ticks_f = (pos_rad / PLANT_TWO_PI) * PLANT_ENC_CPR;
        int32_t ticks_i = (int32_t)lroundf(ticks_f) + jitter;
        MockQEI_SetCount(TIM3, (uint16_t)ticks_i);
    }
}

void Plant_OnStepOut(SimProto_StepOut_t* out) {
    if (!out) return;
    out->has_out_mask = true;
    out->out_mask     = MockGPIO_ReadOutputMask();

    if (SimServo_GetCmd(&out->cmds[0])) {
        out->cmd_count = 1U;
    }
}
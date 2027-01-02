#include "app_main.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "qei.h"
#include "encoder.h"
#include "ema.h"
#include "telemetry.h"
#include "stm32f1xx_hal.h"
#include "uart_tx.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   // led_0 (green)
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    // led_1 (red)

#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0    // btn 0: cycle target
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1    // btn 1: limit switch

/* Timing parameters */
#define MOTION_PERIOD_MS  10U          /* 100 Hz */
#define SAFETY_PERIOD_MS  20U          /*  50 Hz */
#define BLINK_HALF_MS    250U          /*   2 Hz */
#define DEBOUNCE_MS       20U

#define ARM_MAX_RATE_DPS  60.0f
#define ARM_SAFE_ANGLE     0.0f

/* --- Subtask 2.2: EMA tuning --- */
#define EMA_ALPHA_VEL               (0.20f)   /* tune in PlotJuggler during a tap 0 move */

/* --- Subtask 2.3: Overspeed / Disturbance Guard --- */
#define OVERSPEED_THRESH_DEG_S      (100.0f)  /* > 100 deg/s trips (normal move is 60 deg/s) */
#define OVERSPEED_DEBOUNCE_TICKS    (2U)      /* 2 consecutive ticks to avoid noise false-trip */

/* --- Subtask 2.4: Stale / Frozen Encoder Guard --- */
#define STALE_PROF_VEL_THRESH_DEG_S (5.0f)    /* armed only when profiler is actively moving */
#define STALE_ENC_DELTA_DEG         (0.20f)   /* movement needed to count as "moved" */
#define STALE_TIMEOUT_S             (0.30f)   /* 300 ms frozen while moving -> fault */

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS      (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))
#define FLAG_SAFETY_RESET  (1U << 0)

static UART_HandleTypeDef s_huart1;

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };  /* servo PWM */
static TIM_HandleTypeDef s_htim3 = { .Instance = TIM3 };  /* encoder */
static Servo_t           s_arm;
static volatile bool     s_safety_active = false;
static osThreadId_t      s_motion_tid    = NULL;

/* Encoder, EMA & safety guard state */
static Encoder_t         g_enc;
static EMA_t             g_ema_vel;
static uint32_t          g_overspeed_ticks = 0U;
static float             g_prev_angle_deg  = 0.0f;
static float             g_stale_timer_s   = 0.0f;
static volatile bool     g_fault_active    = false;

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

static void Debounce_Init(Debounce_t* db, bool initial, uint32_t now_ms) {
    db->stable         = initial;
    db->last_raw       = initial;
    db->last_change_ms = now_ms;
}

/* Returns true on rising edge (unpressed -> pressed) */
static bool Debounce_Update(Debounce_t* db, bool raw, uint32_t now_ms) {
    bool prev_stable = db->stable;
    if (raw != db->last_raw) {
        db->last_raw       = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return (!prev_stable && db->stable);
}

static void safety_trip_fault(void) {
    g_fault_active = true;
    GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
    if (s_motion_tid != NULL) {
        (void)osThreadFlagsSet(s_motion_tid, FLAG_SAFETY_RESET);
    }
}

static void safety_check_overspeed(float ema_vel_deg_s) {
    if (fabsf(ema_vel_deg_s) > OVERSPEED_THRESH_DEG_S) {
        g_overspeed_ticks++;
        if (g_overspeed_ticks >= OVERSPEED_DEBOUNCE_TICKS) {
            safety_trip_fault();
        }
    } else {
        g_overspeed_ticks = 0U;
    }
}

static void safety_check_stale_encoder(float angle_deg,
                                       float prof_vel_deg_s,
                                       float dt_s) {
    bool profiler_moving = (fabsf(prof_vel_deg_s) > STALE_PROF_VEL_THRESH_DEG_S);
    bool encoder_moved   = (fabsf(angle_deg - g_prev_angle_deg) >= STALE_ENC_DELTA_DEG);

    if (!profiler_moving || encoder_moved) {
        g_stale_timer_s  = 0.0f;
        g_prev_angle_deg = angle_deg;   /* update reference only here */
    } else {
        g_stale_timer_s += dt_s;
        if (g_stale_timer_s >= STALE_TIMEOUT_S) {
            safety_trip_fault();
        }
    }
}

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t   next_tick    = osKernelGetTickCount();
    uint32_t   last_tick    = next_tick;
    uint32_t   last_blink   = next_tick;
    uint8_t    step         = 0U;
    float      prev_cmd_deg = ARM_SAFE_ANGLE;
    Debounce_t cycle_btn;

    Debounce_Init(&cycle_btn, false, next_tick);
    QEI_Init(&s_htim3);
    (void)Encoder_Init(&g_enc, &s_htim3);
    EMA_Init(&g_ema_vel, EMA_ALPHA_VEL);

    for (;;) {
        uint32_t now = osKernelGetTickCount();
        float    dt  = (float)(now - last_tick) / 1000.0f;
        last_tick    = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        uint32_t flags = osThreadFlagsWait(FLAG_SAFETY_RESET, osFlagsWaitAny, 0U);
        if (((flags & osFlagsError) == 0U) && ((flags & FLAG_SAFETY_RESET) != 0U)) {
            step = 0U;
            Profiler_SetTarget(&prof, ARM_SAFE_ANGLE);
        }

        if (!s_safety_active && !g_fault_active) {
            bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
            if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
                step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
                Profiler_SetTarget(&prof, k_waypoints_deg[step]);
            }
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        float prof_vel_deg_s = (dt > 0.0f) ? ((cmd_deg - prev_cmd_deg) / dt) : 0.0f;
        prev_cmd_deg = cmd_deg;

        Servo_SetAngle(&s_arm, cmd_deg);

        /* 1. Read encoder & filter velocity */
        float ema_vel_deg_s = 0.0f;
        if ((dt > 0.0f) && (Encoder_Update(&g_enc, dt) == ENCODER_OK)) {
            EMA_Update(&g_ema_vel, g_enc.omega_deg_s, &ema_vel_deg_s);

            /* 2. Run Subtask 2.3 & 2.4 safety guards */
            if (!g_fault_active) {
                safety_check_overspeed(ema_vel_deg_s);
                safety_check_stale_encoder(g_enc.angle_deg, prof_vel_deg_s, dt);
            }

            /* 3. Telemetry: angle_deg, raw_vel_deg_s, ema_vel_deg_s */
            const float values[3] = { g_enc.angle_deg,
                                      g_enc.omega_deg_s,
                                      ema_vel_deg_s };
            uint8_t frame[TELEMETRY_FRAME_SIZE(3)];
            size_t  len = Telemetry_PackFrame(frame, sizeof(frame),
                                              now, values, 3U);
            if (len > 0U) {
                UART_SendBytes(&s_huart1, frame, (uint16_t)len);
            }
        }

        next_tick += MOTION_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void SafetyTask(void* arg) {
    (void)arg;

    uint32_t   next_tick = osKernelGetTickCount();
    Debounce_t limit_btn;

    Debounce_Init(&limit_btn, false, next_tick);

    for (;;) {
        uint32_t now         = osKernelGetTickCount();
        bool     raw_limit   = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);
        bool     prev_safety = s_safety_active;
        (void)Debounce_Update(&limit_btn, raw_limit, now);

        if (limit_btn.stable) {
            if (!prev_safety && (s_motion_tid != NULL)) {
                (void)osThreadFlagsSet(s_motion_tid, FLAG_SAFETY_RESET);
            }
            s_safety_active = true;
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        } else {
            s_safety_active = false;
            /* Keep led_1 red if an encoder overspeed or stale fault is latched */
            if (!g_fault_active) {
                GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
            }
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_motion_attr = {
    .name       = "MotionTask",
    .stack_size = 1024U,
    .priority   = osPriorityNormal,
};

static const osThreadAttr_t s_safety_attr = {
    .name       = "SafetyTask",
    .stack_size = 1024U,
    .priority   = (osPriority_t)(osPriorityAboveNormal),
};

void App_Init(void) {
    Servo_Init(&s_arm, &s_htim2, TIM_CHANNEL_1);
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_motion_tid = osThreadNew(MotionTask, NULL, &s_motion_attr);
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}
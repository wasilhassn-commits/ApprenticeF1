#include "app_main.h"
#include "gpio_ext.h"
#include "profiler.h"
#include "servo.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"

#include <stdbool.h>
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

static const float k_waypoints_deg[] = { 0.0f, 45.0f, 80.0f, -80.0f };

#define NUM_WAYPOINTS      (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))
#define FLAG_SAFETY_RESET  (1U << 0)

/* Shared hardware handles */
static TIM_HandleTypeDef s_htim2 = { .Instance = TIM2 };
static Servo_t           s_arm;
static volatile bool     s_safety_active = false;
static osThreadId_t      s_motion_tid = NULL;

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

// Returns true on rising edge (unpressed -> pressed)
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

static void MotionTask(void* arg) {
    (void)arg;

    Profiler_t prof;
    Profiler_Init(&prof, ARM_SAFE_ANGLE, ARM_MAX_RATE_DPS);

    uint32_t   next_tick  = osKernelGetTickCount();
    uint32_t   last_tick  = next_tick;
    uint32_t   last_blink = next_tick;
    uint8_t    step       = 0U;
    Debounce_t cycle_btn;

    Debounce_Init(&cycle_btn, false, next_tick);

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

        if (!s_safety_active) {
            bool raw_cycle = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
            if (Debounce_Update(&cycle_btn, raw_cycle, now)) {
                step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
                Profiler_SetTarget(&prof, k_waypoints_deg[step]);
            }
        }

        float cmd_deg = Profiler_Update(&prof, dt);
        Servo_SetAngle(&s_arm, cmd_deg);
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
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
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

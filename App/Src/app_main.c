#include "app_main.h"
#include "cmd_parser.h"
#include "ema.h"
#include "encoder.h"
#include "gpio_ext.h"
#include "motor.h"
#include "pid.h"
#include "qei.h"
#include "telemetry.h"
#include "uart_rx.h"
#include "uart_tx.h"
#include "stm32f1xx_hal.h"
#include "cmsis_os2.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LED_ACTIVE_PORT  GPIOC
#define LED_ACTIVE_PIN   GPIO_PIN_13   /* led_0 */
#define LED_SAFETY_PORT  GPIOA
#define LED_SAFETY_PIN   GPIO_PIN_1    /* led_1 */
#define BTN_CYCLE_PORT   GPIOB
#define BTN_CYCLE_PIN    GPIO_PIN_0
#define BTN_LIMIT_PORT   GPIOB
#define BTN_LIMIT_PIN    GPIO_PIN_1

#define CONTROL_PERIOD_MS  10U   /* 100 Hz */
#define SAFETY_PERIOD_MS   20U
#define BLINK_HALF_MS     250U
#define DEBOUNCE_MS        20U

#define DEFAULT_RATE_DPS   60.0f
#define SAFE_ANGLE          0.0f
#define EMA_ALPHA_VEL       0.20f

#define OVERSPEED_THRESH_DEG_S      400.0f /* raised: step moves are fast */
#define OVERSPEED_DEBOUNCE_TICKS    5U
#define STALE_PROF_VEL_THRESH_DEG_S 5.0f
#define STALE_ENC_DELTA_DEG         0.20f
#define STALE_TIMEOUT_S             0.30f

#define FLAG_LIMIT_TRIP   (1U << 0)
#define CMD_QUEUE_LEN     8U

static const float k_waypoints_deg[] = { 0.0f, 45.0f, -45.0f };
#define NUM_WAYPOINTS (sizeof(k_waypoints_deg) / sizeof(k_waypoints_deg[0]))

/* Ownership:
 *  ControlTask: motor, encoder, PID config/state, target, UART TX
 *  UartRxTask:  UART RX and parser; talks to ControlTask through s_cmd_queue
 *  SafetyTask:  limit switch and led_1 */
static UART_HandleTypeDef s_huart1;
static TIM_HandleTypeDef  s_htim2 = { .Instance = TIM2 };  /* motor PWM */
static TIM_HandleTypeDef  s_htim3 = { .Instance = TIM3 };  /* encoder */

static osThreadId_t       s_control_tid;
static osMessageQueueId_t s_cmd_queue;
static volatile bool      s_limit_active; /* written by SafetyTask only */
static volatile bool      s_fault_latched; /* written by ControlTask only */

typedef struct {
    bool     stable;
    bool     last_raw;
    uint32_t last_change_ms;
} Debounce_t;

/* Returns true on a rising edge */
static bool Debounce_Update(Debounce_t *db, bool raw, uint32_t now_ms)
{
    const bool prev = db->stable;
    if (raw != db->last_raw) {
        db->last_raw = raw;
        db->last_change_ms = now_ms;
    } else if ((now_ms - db->last_change_ms) >= DEBOUNCE_MS) {
        db->stable = raw;
    }
    return !prev && db->stable;
}

static float slew(float current, float target, float rate_dps, float dt_s)
{
    if (rate_dps <= 0.0f) {
        return target; /* raw step mode */
    }
    const float step = rate_dps * dt_s;
    if (target > current + step) return current + step;
    if (target < current - step) return current - step;
    return target;
}

static void send_telemetry(uint32_t now, float target, float angle,
                           float effort, const PID_State_t *pid)
{
    /* target, angle, effort, p, i, d */
    const float values[6] = { target, angle, effort,
                              pid->p_term, pid->i_term, pid->d_term };
    uint8_t frame[TELEMETRY_FRAME_SIZE(6)];
    const size_t len = Telemetry_PackFrame(frame, sizeof(frame), now, values, 6U);
    if (len > 0U) {
        UART_SendBytes(&s_huart1, frame, (uint16_t)len);
    }
}

static void ControlTask(void *arg)
{
    (void)arg;

    /* Starting guesses: tune live over UART */
    PID_Config_t cfg = { .kp = 0.02f, .ki = 0.0f, .kd = 0.002f,
                         .out_min = -1.0f, .out_max = 1.0f, .d_alpha = 0.3f };
    PID_State_t pid;
    Motor_t     motor;
    Encoder_t   enc;
    EMA_t       ema_vel;
    Debounce_t  cycle_btn = { 0 };

    float    target = SAFE_ANGLE;
    float    setpoint = SAFE_ANGLE;
    float    rate_dps = DEFAULT_RATE_DPS;
    float    stale_ref_deg = 0.0f;
    float    stale_timer_s = 0.0f;
    uint32_t overspeed_ticks = 0U;
    uint8_t  step = 0U;
    bool     retracting = false;

    PID_Reset(&pid);
    Motor_Init(&motor, &s_htim2, TIM_CHANNEL_1);
    QEI_Init(&s_htim3);
    (void)Encoder_Init(&enc, &s_htim3);
    (void)EMA_Init(&ema_vel, EMA_ALPHA_VEL);

    uint32_t next_tick = osKernelGetTickCount();
    uint32_t last_tick = next_tick;
    uint32_t last_blink = next_tick;

    for (;;) {
        const uint32_t now = osKernelGetTickCount();
        const float    dt = (float)(now - last_tick) / 1000.0f;
        last_tick = now;

        if ((now - last_blink) >= BLINK_HALF_MS) {
            last_blink = now;
            GPIOExt_TogglePin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
        }

        const uint32_t flags = osThreadFlagsWait(FLAG_LIMIT_TRIP, osFlagsWaitAny, 0U);
        const bool tripped = ((flags & osFlagsError) == 0U) &&
                             ((flags & FLAG_LIMIT_TRIP) != 0U);
        if (tripped) {
            retracting = true; /* stays set after the switch releases */
        }
        const bool limit = retracting || s_limit_active;

        Cmd_t cmd;
        while (osMessageQueueGet(s_cmd_queue, &cmd, NULL, 0U) == osOK) {
            switch (cmd.type) {
            case CMD_KP:     cfg.kp = cmd.value; break;
            case CMD_KI:     cfg.ki = cmd.value; break;
            case CMD_KD:     cfg.kd = cmd.value; break;
            case CMD_RATE:   rate_dps = cmd.value; break;
            case CMD_TARGET: if (!limit) target = cmd.value; break;
            default: break;
            }
        }

        const bool pressed = (GPIOExt_ReadPin(BTN_CYCLE_PORT, BTN_CYCLE_PIN) != 0U);
        if (Debounce_Update(&cycle_btn, pressed, now) && !limit) {
            step = (uint8_t)((step + 1U) % NUM_WAYPOINTS);
            target = k_waypoints_deg[step];
        }

        if (dt > 0.0f && Encoder_Update(&enc, dt) == ENCODER_OK) {
            float vel = 0.0f;
            (void)EMA_Update(&ema_vel, enc.omega_deg_s, &vel);

            if (tripped) {
                setpoint = enc.angle_deg; /* retract from where the arm is */
                step = 0U;
            }
            if (limit) {
                target = SAFE_ANGLE;
            }

            const float prev_setpoint = setpoint;
            setpoint = slew(setpoint, target,
                            limit ? 30.0f : rate_dps, dt);
            if (setpoint == SAFE_ANGLE) {
                retracting = false;
            }

            /* Overspeed guard */
            overspeed_ticks = (fabsf(vel) > OVERSPEED_THRESH_DEG_S)
                                  ? overspeed_ticks + 1U : 0U;

            /* Stale encoder guard (profiled moves) */
            const bool moving = fabsf(setpoint - prev_setpoint) / dt >
                                STALE_PROF_VEL_THRESH_DEG_S;
            if (!moving || fabsf(enc.angle_deg - stale_ref_deg) >= STALE_ENC_DELTA_DEG) {
                stale_timer_s = 0.0f;
                stale_ref_deg = enc.angle_deg;
            } else {
                stale_timer_s += dt;
            }

            if (overspeed_ticks >= OVERSPEED_DEBOUNCE_TICKS ||
                stale_timer_s >= STALE_TIMEOUT_S) {
                s_fault_latched = true;
            }

            float effort = 0.0f;
            if (s_fault_latched) {
                PID_Reset(&pid); /* motor disabled: feedback not trusted */
            } else {
                effort = PID_Update(&cfg, &pid, setpoint, enc.angle_deg, dt);
            }
            Motor_SetEffort(&motor, effort);
            send_telemetry(now, setpoint, enc.angle_deg, effort, &pid);
        }

        next_tick += CONTROL_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static void UartRxTask(void *arg)
{
    (void)arg;

    CmdParser_t parser;
    CmdParser_Init(&parser);

    for (;;) {
        uint8_t rx[16];
        const uint16_t n = UART_ReceiveBytes(&s_huart1, rx, sizeof(rx), osWaitForever);
        if (n == 0U) {
            (void)osDelay(10U); /* never spin if the UART is not ready */
            continue;
        }
        for (uint16_t k = 0U; k < n; k++) {
            Cmd_t cmd;
            if (CmdParser_Feed(&parser, (char)rx[k], &cmd) && cmd.type != CMD_INVALID) {
                (void)osMessageQueuePut(s_cmd_queue, &cmd, 0U, 0U);
            }
        }
    }
}

static void SafetyTask(void *arg)
{
    (void)arg;

    Debounce_t limit_sw = { 0 };
    uint32_t next_tick = osKernelGetTickCount();

    for (;;) {
        const bool raw = (GPIOExt_ReadPin(BTN_LIMIT_PORT, BTN_LIMIT_PIN) != 0U);
        const bool rising = Debounce_Update(&limit_sw, raw, osKernelGetTickCount());

        s_limit_active = limit_sw.stable;
        if (rising) {
            (void)osThreadFlagsSet(s_control_tid, FLAG_LIMIT_TRIP);
        }

        if (s_limit_active || s_fault_latched) {
            GPIOExt_SetPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        } else {
            GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);
        }

        next_tick += SAFETY_PERIOD_MS;
        (void)osDelayUntil(next_tick);
    }
}

static const osThreadAttr_t s_control_attr = {
    .name = "ControlTask", .stack_size = 1024U, .priority = osPriorityNormal,
};
static const osThreadAttr_t s_rx_attr = {
    .name = "UartRxTask", .stack_size = 1024U, .priority = osPriorityNormal,
};
static const osThreadAttr_t s_safety_attr = {
    .name = "SafetyTask", .stack_size = 1024U, .priority = osPriorityAboveNormal,
};

void App_Init(void)
{
    s_huart1.Instance = USART1;
    GPIOExt_ClearPin(LED_ACTIVE_PORT, LED_ACTIVE_PIN);
    GPIOExt_ClearPin(LED_SAFETY_PORT, LED_SAFETY_PIN);

    s_cmd_queue = osMessageQueueNew(CMD_QUEUE_LEN, sizeof(Cmd_t), NULL);
    s_control_tid = osThreadNew(ControlTask, NULL, &s_control_attr);
    (void)osThreadNew(UartRxTask, NULL, &s_rx_attr);
    (void)osThreadNew(SafetyTask, NULL, &s_safety_attr);
}

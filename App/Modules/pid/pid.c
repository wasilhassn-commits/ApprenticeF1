#include "pid.h"

#include <math.h>
#include <stddef.h>

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void PID_Reset(PID_State_t *s)
{
    if (s != NULL) {
        *s = (PID_State_t){0};
    }
}

float PID_Update(const PID_Config_t *c, PID_State_t *s,
                 float setpoint, float measurement, float dt_s)
{
    if (c == NULL || s == NULL) {
        return 0.0f;
    }

    /* Invalid input: hold the last output, leave the state untouched */
    if (!isfinite(setpoint) || !isfinite(measurement) ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return s->output;
    }

    const float error = setpoint - measurement;
    const float p = c->kp * error;

    /* D acts on the measurement, so a setpoint step causes no kick */
    float d_filt = s->d_filt;
    if (s->primed) {
        const float rate = (measurement - s->prev_meas) / dt_s;
        d_filt += c->d_alpha * (rate - d_filt);
    }
    const float d = -c->kd * d_filt;

    /* Anti-windup: reject integration that pushes further into saturation */
    const float i_new = clampf(s->i_term + c->ki * error * dt_s,
                               c->out_min, c->out_max);
    const float unsat = p + i_new + d;
    const bool winding_up = (unsat > c->out_max && i_new > s->i_term) ||
                            (unsat < c->out_min && i_new < s->i_term);
    if (!winding_up) {
        s->i_term = i_new;
    }

    s->p_term = p;
    s->d_term = d;
    s->d_filt = d_filt;
    s->prev_meas = measurement;
    s->primed = true;
    s->output = clampf(p + s->i_term + d, c->out_min, c->out_max);

    return s->output;
}
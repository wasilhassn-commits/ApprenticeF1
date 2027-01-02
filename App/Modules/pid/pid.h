#pragma once
#include <stdbool.h>

typedef struct {
    float kp;               /* effort per deg */
    float ki;               /* effort per (deg*s) */
    float kd;               /* effort per (deg/s) */
    float out_min, out_max; /* e.g. -1, +1 */
    float d_alpha;          /* D low-pass, (0,1]; 1 = no filtering */
} PID_Config_t;

typedef struct {
    float p_term, i_term, d_term; /* in effort units, for telemetry */
    float d_filt;                 /* filtered measurement rate, deg/s */
    float prev_meas;              /* deg */
    float output;                 /* last output */
    bool  primed;                 /* false until first sample */
} PID_State_t;

void  PID_Reset(PID_State_t *s);
float PID_Update(const PID_Config_t *c, PID_State_t *s,
                 float setpoint, float measurement, float dt_s);
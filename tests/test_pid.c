#undef NDEBUG /* keep assert() active in every build type */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "pid.h"

#define DT 0.01f

static const PID_Config_t CFG = {
    .kp = 0.01f, .ki = 1.0f, .kd = 0.01f,
    .out_min = -1.0f, .out_max = 1.0f, .d_alpha = 1.0f,
};

static void test_bad_dt(void)
{
    PID_State_t s;
    PID_Reset(&s);
    const float out = PID_Update(&CFG, &s, 10.0f, 0.0f, DT);
    const float i = s.i_term;

    assert(PID_Update(&CFG, &s, 45.0f, 5.0f, 0.0f) == out);
    assert(PID_Update(&CFG, &s, 45.0f, 5.0f, -DT) == out);
    assert(PID_Update(&CFG, &s, 45.0f, 5.0f, NAN) == out);
    assert(s.i_term == i && s.prev_meas == 0.0f);
}

static void test_sign(void)
{
    PID_State_t s;
    PID_Reset(&s);
    assert(PID_Update(&CFG, &s, 10.0f, 0.0f, DT) > 0.0f);
    PID_Reset(&s);
    assert(PID_Update(&CFG, &s, -10.0f, 0.0f, DT) < 0.0f);

    /* a rising measurement must be opposed by D */
    PID_Reset(&s);
    PID_Update(&CFG, &s, 0.0f, 0.0f, DT);
    PID_Update(&CFG, &s, 0.0f, 1.0f, DT);
    assert(s.d_term < 0.0f);
}

static void test_no_derivative_kick(void)
{
    PID_State_t s;
    PID_Reset(&s);
    PID_Update(&CFG, &s, 0.0f, 0.0f, DT);
    PID_Update(&CFG, &s, 45.0f, 0.0f, DT);
    assert(s.d_term == 0.0f);
}

static void test_clamping(void)
{
    PID_State_t s;
    PID_Reset(&s);
    assert(PID_Update(&CFG, &s, 1000.0f, 0.0f, DT) == CFG.out_max);
    PID_Reset(&s);
    assert(PID_Update(&CFG, &s, -1000.0f, 0.0f, DT) == CFG.out_min);
}

static void test_anti_windup(void)
{
    PID_State_t s;
    PID_Reset(&s);
    for (int k = 0; k < 500; k++) { /* arm held at 0 for 5 s */
        PID_Update(&CFG, &s, 45.0f, 0.0f, DT);
    }
    assert(s.i_term < 0.6f); /* would reach 1.0 without anti-windup */

    /* jump past the target: output must leave the limit at once */
    PID_Update(&CFG, &s, 45.0f, 50.0f, DT);
    assert(s.output < CFG.out_max);
}

int main(void)
{
    test_bad_dt();
    test_sign();
    test_no_derivative_kick();
    test_clamping();
    test_anti_windup();
    puts("test_pid: all passed");
    return 0;
}
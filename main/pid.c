#include "pid.h"

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

void pid_init(pid_ctrl_t *c, float kp, float ki, float kd,
              float out_min, float out_max, float d_alpha)
{
    c->kp = kp;
    c->ki = ki;
    c->kd = kd;
    c->out_min = out_min;
    c->out_max = out_max;
    c->d_alpha = d_alpha;
    pid_reset(c);
}

void pid_reset(pid_ctrl_t *c)
{
    c->integral = 0.0f;
    c->prev_meas = 0.0f;
    c->d_filt = 0.0f;
    c->first = true;
}

float pid_update(pid_ctrl_t *c, float setpoint, float meas, float dt, float ff, pid_terms_t *t)
{
    float err = setpoint - meas;
    float p = c->kp * err;

    float d = 0.0f;
    if (!c->first && dt > 0.0f) {
        float raw = -(meas - c->prev_meas) / dt;
        c->d_filt += c->d_alpha * (raw - c->d_filt);
        d = c->kd * c->d_filt;
    }
    c->prev_meas = meas;
    c->first = false;

    float i_next = c->integral + c->ki * err * dt;
    float unsat = ff + p + i_next + d;
    bool push_up   = unsat > c->out_max && err > 0.0f;
    bool push_down = unsat < c->out_min && err < 0.0f;
    if (!push_up && !push_down) {
        c->integral = i_next;
    }

    float out = clampf(ff + p + c->integral + d, c->out_min, c->out_max);
    if (t) {
        t->p = p;
        t->i = c->integral;
        t->d = d;
        t->ff = ff;
        t->out = out;
    }
    return out;
}
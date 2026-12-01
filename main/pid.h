#pragma once
#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float out_min, out_max;
    float d_alpha;
    float integral;
    float prev_meas;
    float d_filt;
    bool  first;
} pid_ctrl_t;

typedef struct {
    float p, i, d, ff, out;
} pid_terms_t;

void  pid_init(pid_ctrl_t *c, float kp, float ki, float kd,
               float out_min, float out_max, float d_alpha);
void  pid_reset(pid_ctrl_t *c);
float pid_update(pid_ctrl_t *c, float setpoint, float meas, float dt, float ff, pid_terms_t *terms);
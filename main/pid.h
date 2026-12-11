#ifndef PID_H
#define PID_H

#include <stdio.h>
#include <stdint.h>

typedef struct {
    float kp, ki, kd;
    float out_min, out_max; // e.g., -100.0f, 100.0f
    float integral;
    float prev_measurement;
    int initialized;        // prevents a D-spike on the very first call
} pid_t;


float pid_update(pid_t *pid, float setpoint, float measurement, float dt);

#endif
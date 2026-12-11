#include "pid.h"


float pid_update(pid_t *pid, float setpoint, float measurement, float dt) {
    float error = setpoint - measurement;

    // 1. Proportional
    float p = pid->kp * error;

    // 2. Derivative on measurement (0 on the very first call)
    float d = 0.0f;
    if (pid->initialized) {
        d = -pid->kd * (measurement - pid->prev_measurement) / dt;
    }
    pid->prev_measurement = measurement;
    pid->initialized = 1;

    // 3. Integral with anti-windup (only commit if output isn't saturated)
    float new_integral = pid->integral + (error * dt);
    float output = p + (pid->ki * new_integral) + d;

    if (output > pid->out_max) {
        output = pid->out_max;
        // Saturated high: don't save new_integral
    } else if (output < pid->out_min) {
        output = pid->out_min;
        // Saturated low: don't save new_integral
    } else {
        // Not saturated: safe to keep integrating
        pid->integral = new_integral;
    }

    return output;
}
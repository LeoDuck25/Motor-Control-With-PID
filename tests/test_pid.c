#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "pid.h"

#define EPSILON 1e-4f

static void assert_near(float actual, float expected, const char *msg) {
    if (fabsf(actual - expected) > EPSILON) {
        fprintf(stderr, "FAIL: %s (expected %.4f, got %.4f)\n", msg, expected, actual);
        assert(0);
    }
}

static pid_t make_pid(float kp, float ki, float kd) {
    pid_t pid = {
        .kp = kp,
        .ki = ki,
        .kd = kd,
        .out_min = -100.0f,
        .out_max = 100.0f,
        .integral = 0.0f,
        .prev_measurement = 0.0f,
        .initialized = 0,
    };
    return pid;
}

static void test_proportional_only(void) {
    pid_t pid = make_pid(2.0f, 0.0f, 0.0f);
    float out = pid_update(&pid, 10.0f, 4.0f, 0.01f); // error = 6.0
    assert_near(out, 12.0f, "P-only output");
    printf("PASS: test_proportional_only\n");
}

static void test_output_limits(void) {
    pid_t pid = make_pid(5.0f, 0.0f, 0.0f);

    float high = pid_update(&pid, 1000.0f, 0.0f, 0.01f);
    assert_near(high, 100.0f, "Upper clamp at +100%");

    float low = pid_update(&pid, -1000.0f, 0.0f, 0.01f);
    assert_near(low, -100.0f, "Lower clamp at -100%");

    printf("PASS: test_output_limits\n");
}

static void test_anti_windup(void) {
    pid_t pid = make_pid(1.0f, 10.0f, 0.0f);
    float dt = 0.01f;

    // Pin the output at +100% for 5 seconds (500 ticks)
    for (int i = 0; i < 500; i++) {
        float out = pid_update(&pid, 200.0f, 0.0f, dt);
        assert_near(out, 100.0f, "Saturated during stall");
    }

    // Integral should NOT have wound up while saturated
    assert_near(pid.integral, 0.0f, "Integral stayed 0 while saturated");

    // Once error drops to 0, output should drop immediately instead of staying pinned
    float out = pid_update(&pid, 100.0f, 100.0f, dt);
    assert_near(out, 0.0f, "Output recovers immediately after saturation");

    printf("PASS: test_anti_windup\n");
}

static void test_step_input_first_output(void) {
    pid_t pid = make_pid(1.5f, 2.0f, 0.5f);
    float dt = 0.01f;

    // Step setpoint from 0 -> 50 while measurement is 0
    // Expected: P = 1.5 * 50 = 75.0, I = 2.0 * (50 * 0.01) = 1.0, D = 0.0 (no derivative kick)
    float out = pid_update(&pid, 50.0f, 0.0f, dt);
    assert_near(out, 76.0f, "First step output has no derivative kick");

    printf("PASS: test_step_input_first_output\n");
}

int main(void) {
    test_proportional_only();
    test_output_limits();
    test_anti_windup();
    test_step_input_first_output();
    printf("All PID tests passed.\n");
    return 0;
}
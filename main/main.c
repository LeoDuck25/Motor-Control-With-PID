//Unlike project 1, the code provided by the official ESP-IDF docs for motor encoders seems less complicated, so I'll try to understand it
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include <stdio.h>
#include "driver/ledc.h"
#include "esp_err.h"
#include "sdkconfig.h"
#include "esp_pm.h"
#include "esp_timer.h"

#include "pid.h"

static const char *TAG = "PULSE COUNTER";
static const char *TAG1 = "MOTOR CONTROLLER";

//Not too sure what these do yet but I guess I'll figure it out
#define PCNT_HIGH_LIMIT 32767 //16 bit limit
#define PCNT_LOW_LIMIT  -32767

#define EC_GPIO_A 32
#define EC_GPIO_B 33

#define LEDC_TIMER              LEDC_TIMER_0
#define LEDC_MODE               LEDC_LOW_SPEED_MODE
#define LEDC_OUTPUT_IO          (20) // Define the output GPIO
#define LEDC_CHANNEL            LEDC_CHANNEL_0
#define LEDC_DUTY_RES           LEDC_TIMER_10_BIT // Set duty resolution to 10 bits
#define LEDC_DUTY               (512) // Set duty to 50%. (2 ** 10) * 50% = 512
#define LEDC_CLK_SRC            LEDC_AUTO_CLK // choose a clock source that can maintain during light sleep
#define LEDC_FREQUENCY          (20000) // Frequency in Hertz. Set frequency at 20000 Hz
//Note: Online resources says having too high frequency can damage the mechanical parts. Why is that. Also what is the pros and cons of lower vs high frequency.
#define DRIVER_IN1_GPIO         25
#define DRIVER_IN2_GPIO         26
#define PWM_MAX 1023   // 10-bit

#define TIMING_GPIO       4      // Spare GPIO for logic analyzer
#define CONTROL_PERIOD_MS 10     // 100 Hz
#define PPR               11.0f  // JGA25-370 encoder pulses per rev
#define GEAR_RATIO        34.0f

typedef struct {
    float time;
    float setpoint;
    float speed;
    float duty;
} telemetry_struct; 

QueueHandle_t xTelemetryQueue;

/*
static void example_ledc_init(void)
{
    // Prepare and then apply the LEDC PWM timer configuration
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .duty_resolution  = LEDC_DUTY_RES,
        .timer_num        = LEDC_TIMER,
        .freq_hz          = LEDC_FREQUENCY,  // Set output frequency at 4 kHz
        .clk_cfg          = LEDC_CLK_SRC,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Prepare and then apply the LEDC PWM channel configuration
    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL,
        .timer_sel      = LEDC_TIMER,
        .gpio_num       = LEDC_OUTPUT_IO,
        .duty           = 0, // Set duty to 0%
        .hpoint         = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}
*/

pcnt_unit_handle_t pcnt_unit = NULL;

void control_task(void *pvParameters) {
    // Configure timing probe GPIO
    gpio_reset_pin(TIMING_GPIO);
    gpio_set_direction(TIMING_GPIO, GPIO_MODE_OUTPUT);
    int pin_state = 0;

    pid_t motor_pid = {
        .kp = 4.0f,
        .ki = 15.0f,
        .kd = 0.05f,
        .integral = 0.0f,
        .prev_measurement = 0.0f,
        .out_min = -PWM_MAX,
        .out_max =  PWM_MAX,
    };

    TickType_t xLastWakeTime = xTaskGetTickCount();
    int prev_count = 0;
    const float dt = CONTROL_PERIOD_MS / 1000.0f;
    float setpoint_rpm = 100.0f;

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

        pin_state = !pin_state;
        gpio_set_level(TIMING_GPIO, pin_state);

        // 1. Measure
        int count = 0;
        ESP_ERROR_CHECK(pcnt_unit_get_count(pcnt_unit, &count));
        int delta = count - prev_count;
        prev_count = count;

        if (count > 20000 || count < -20000) {
            pcnt_unit_clear_count(pcnt_unit);
            prev_count = 0;
        }

        float speed_rpm = ((float)delta / (PPR * 4.0f * GEAR_RATIO)) * (60.0f / dt);

        // 2. Compute PID & Actuate
        float duty = pid_update(&motor_pid, setpoint_rpm, speed_rpm, dt);
        motor_set((int)duty);

        // 3. Log real telemetry
        telemetry_struct telemetry = {
            .time     = esp_timer_get_time() / 1e6f,
            .setpoint = setpoint_rpm,
            .speed    = speed_rpm,
            .duty     = duty,
        };
        xQueueSend(xTelemetryQueue, &telemetry, 0);
    }
}

void logger_task(void *pvParameters) {
    telemetry_struct telemetry;
    printf("time,setpoint,speed,duty\n"); // CSV header

    while (1) {
        if (xQueueReceive(xTelemetryQueue, &telemetry, portMAX_DELAY) == pdPASS) {
            printf("%.3f,%.2f,%.2f,%.2f\n",
                   telemetry.time, telemetry.setpoint, telemetry.speed, telemetry.duty);
        }
    }
}
/*
void motor_set(int duty) {
    gpio_config_t io_conf_in1 = {
        .pin_bit_mask = (1ULL << DRIVER_IN1_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_in1);

    gpio_config_t io_conf_in2 = {
        .pin_bit_mask = (1ULL << DRIVER_IN2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf_in2);

    // Pull pin HIGH (3.3 V)
    if (duty > 0) {    
        gpio_set_level(DRIVER_IN1_GPIO, 0);
        gpio_set_level(DRIVER_IN2_GPIO, 1);
    }
    else {
        gpio_set_level(DRIVER_IN1_GPIO, 1);
        gpio_set_level(DRIVER_IN2_GPIO, 0); 
    }

}
*/


static void motor_pwm_init(void) {
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT, .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = { .speed_mode = LEDC_LOW_SPEED_MODE, .timer_sel = LEDC_TIMER_0, .duty = 0 };
    c.channel = LEDC_CHANNEL_0; c.gpio_num = DRIVER_IN1_GPIO; ESP_ERROR_CHECK(ledc_channel_config(&c));
    c.channel = LEDC_CHANNEL_1; c.gpio_num = DRIVER_IN2_GPIO; ESP_ERROR_CHECK(ledc_channel_config(&c));
}

void motor_set(int duty) {               // -1023..+1023, sign = direction, 0 = coast
    if (duty >  PWM_MAX) duty =  PWM_MAX;
    if (duty < -PWM_MAX) duty = -PWM_MAX;
    uint32_t in1 = duty > 0 ?  duty : 0;
    uint32_t in2 = duty < 0 ? -duty : 0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, in1);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, in2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

void app_main(void)
{
    //Long story short these are the things that actually count the edges
    ESP_LOGI(TAG, "install pcnt unit");
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_HIGH_LIMIT,
        .low_limit = PCNT_LOW_LIMIT,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));

    ESP_LOGI(TAG, "set glitch filter");
    pcnt_glitch_filter_config_t filter_config = {
        //Not sure what "noise" is in this instance, I'll assume that any edges that's less than 1000nm apart isn't counted
        .max_glitch_ns = 1000,
    };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcnt_unit, &filter_config));

    //Signal travels through a channel to be read by unit?
    ESP_LOGI(TAG, "install pcnt channels");
    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = EC_GPIO_A,
        .level_gpio_num = EC_GPIO_B,
    };
    pcnt_channel_handle_t pcnt_chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_a_config, &pcnt_chan_a));
    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = EC_GPIO_B,
        .level_gpio_num = EC_GPIO_A,
    };
    pcnt_channel_handle_t pcnt_chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_b_config, &pcnt_chan_b));

    ESP_LOGI(TAG, "set edge and level actions for pcnt channels");
    //Set channel action on what to do when an pos edge or neg edge occurs 
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    //Set channel action on what to do when level is high/low
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_LOGI(TAG, "enable pcnt unit");
    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_LOGI(TAG, "clear pcnt unit");
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_LOGI(TAG, "start pcnt unit");
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));

    motor_pwm_init();
    // Set duty to 50%
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, LEDC_DUTY));
    // Update duty to apply the new value
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));
    motor_set(LEDC_DUTY);

    xTelemetryQueue = xQueueCreate(32, sizeof(telemetry_struct));
    configASSERT(xTelemetryQueue != NULL);

    xTaskCreate(control_task, "control", 4096, NULL, 5, NULL);
    xTaskCreate(logger_task,  "logger",  4096, NULL, 2, NULL);
}


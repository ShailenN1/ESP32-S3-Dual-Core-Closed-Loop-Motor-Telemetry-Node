#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_oneshot.h"

/* --- Hardware Pin Definitions (Matches Wokwi diagram.json) --- */
#define PIN_POT_ADC_UNIT    ADC_UNIT_1
#define PIN_POT_ADC_CHAN    ADC_CHANNEL_0   // GPIO 1 on ESP32-S3
#define PIN_PWM_FWD         4               // Green LED (PWM A)
#define PIN_PWM_REV         5               // Red LED (PWM B)
#define PIN_FAULT_IN        GPIO_NUM_6      // Active-LOW Fault Button
#define PIN_ENC_A           7               // KY-040 CLK
#define PIN_ENC_B           8               // KY-040 DT

/* --- Control & Telemetry Timing --- */
#define CONTROL_FREQ_HZ     100             // 100 Hz (10 ms) for readable Wokwi simulation
#define TELEM_DECIM         10              // 10 Hz CSV output (100 / 10)
#define PWM_PERIOD_TICKS    1000            // 20 MHz timer -> 1000 ticks = 20 kHz PWM

/* --- Shared Inter-Core Data Structures --- */
typedef struct {
    float target_vel_cps;
    float kp;
    float ki;
    float kd;
    bool  enable;
} ControlCommand_t;

typedef struct __attribute__((packed)) {
    uint32_t timestamp_ms;
    int32_t  encoder_count;
    float    measured_vel_cps;
    float    target_vel_cps;
    float    pwm_duty_pct;
    uint8_t  fault;
} TelemetryFrame_t;

/* --- Global Handles --- */
static QueueHandle_t             s_cmd_queue     = NULL;
static RingbufHandle_t           s_telem_ringbuf = NULL;
static pcnt_unit_handle_t        s_pcnt_unit     = NULL;
static mcpwm_cmpr_handle_t       s_comparator    = NULL;
static mcpwm_gen_handle_t        s_gen_fwd       = NULL;
static mcpwm_gen_handle_t        s_gen_rev       = NULL;
static adc_oneshot_unit_handle_t s_adc_handle    = NULL;

/* =========================================================================
- HARDWARE INITIALIZATION
- ========================================================================= */

static void init_pcnt_encoder(void) {
    pcnt_unit_config_t unit_cfg = {
        .low_limit  = -32768,
        .high_limit = 32767,
    };
    unit_cfg.flags.accum_count = true;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &s_pcnt_unit));

    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_pcnt_unit, &filter_cfg));

    pcnt_chan_config_t chan_a_cfg = { .edge_gpio_num = PIN_ENC_A, .level_gpio_num = PIN_ENC_B };
    pcnt_chan_config_t chan_b_cfg = { .edge_gpio_num = PIN_ENC_B, .level_gpio_num = PIN_ENC_A };
    pcnt_channel_handle_t chan_a = NULL, chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt_unit, &chan_a_cfg, &chan_a));
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt_unit, &chan_b_cfg, &chan_b));

    // 4x Quadrature Decoding
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(s_pcnt_unit, 32767));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(s_pcnt_unit, -32768));
    ESP_ERROR_CHECK(pcnt_unit_enable(s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(s_pcnt_unit));
}

static void init_mcpwm_driver(void) {
    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 20000000, // 20 MHz
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = PWM_PERIOD_TICKS,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, &timer));

    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t oper_cfg = { .group_id = 0 };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    mcpwm_comparator_config_t cmp_cfg = {};
    cmp_cfg.flags.update_cmp_on_tez = true;
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cmp_cfg, &s_comparator));

    mcpwm_generator_config_t gen_fwd_cfg = { .gen_gpio_num = PIN_PWM_FWD };
    mcpwm_generator_config_t gen_rev_cfg = { .gen_gpio_num = PIN_PWM_REV };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gen_fwd_cfg, &s_gen_fwd));
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gen_rev_cfg, &s_gen_rev));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        s_gen_fwd, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        s_gen_fwd, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_comparator, MCPWM_GEN_ACTION_LOW)));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        s_gen_rev, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        s_gen_rev, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_comparator, MCPWM_GEN_ACTION_LOW)));

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
}

static void init_potentiometer_adc(void) {
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = PIN_POT_ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, PIN_POT_ADC_CHAN, &chan_cfg));
}

static inline void set_motor_pwm(float duty_pct) {
    if (duty_pct > 100.0f)  duty_pct = 100.0f;
    if (duty_pct < -100.0f) duty_pct = -100.0f;

    uint32_t compare_val = (uint32_t)((fabsf(duty_pct) / 100.0f) * PWM_PERIOD_TICKS);

    if (duty_pct > 0.0f) {
        mcpwm_generator_set_force_level(s_gen_rev, 0, true);
        mcpwm_generator_set_force_level(s_gen_fwd, -1, true);
    } else if (duty_pct < 0.0f) {
        mcpwm_generator_set_force_level(s_gen_fwd, 0, true);
        mcpwm_generator_set_force_level(s_gen_rev, -1, true);
    } else {
        mcpwm_generator_set_force_level(s_gen_fwd, 0, true);
        mcpwm_generator_set_force_level(s_gen_rev, 0, true);
    }
    mcpwm_comparator_set_compare_value(s_comparator, compare_val);
}

/* =========================================================================
- CORE 1: DETERMINISTIC CLOSED-LOOP CONTROL TASK
- ========================================================================= */

static void motor_control_task(void *pvParameters) {
    ControlCommand_t active_cmd = {
        .target_vel_cps = 0.0f,
        .kp = 1.8f,
        .ki = 0.6f,
        .kd = 0.05f,
        .enable = true
    };

    const float dt = 1.0f / (float)CONTROL_FREQ_HZ;
    int32_t prev_count = 0;
    float integral = 0.0f;
    float prev_error = 0.0f;
    uint32_t tick_div = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(1000 / CONTROL_FREQ_HZ);

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);

        // 1. Non-blocking fetch of latest setpoint from Core 0
        xQueueReceive(s_cmd_queue, &active_cmd, 0);

        // 2. Read hardware fault pin (active LOW)
        uint8_t fault = (gpio_get_level(PIN_FAULT_IN) == 0) ? 1 : 0;

        // 3. Read hardware PCNT encoder
        int current_count = 0;
        pcnt_unit_get_count(s_pcnt_unit, &current_count);
        int32_t delta = current_count - prev_count;
        prev_count = current_count;

        float measured_vel = (float)delta / dt;
        float output_duty = 0.0f;

        // 4. Discrete PID Loop
        if (active_cmd.enable && !fault) {
            float error = active_cmd.target_vel_cps - measured_vel;
            integral += error * dt;

            if (integral > 100.0f)  integral = 100.0f;
            if (integral < -100.0f) integral = -100.0f;

            float derivative = (error - prev_error) / dt;
            prev_error = error;

            output_duty = (active_cmd.kp * error) +
                          (active_cmd.ki * integral) +
                          (active_cmd.kd * derivative);
        } else {
            integral = 0.0f;
            prev_error = 0.0f;
            output_duty = 0.0f;
        }

        set_motor_pwm(output_duty);

        // 5. Push decimated telemetry frame to Core 0 ring buffer
        if (++tick_div >= TELEM_DECIM) {
            tick_div = 0;
            TelemetryFrame_t frame = {
                .timestamp_ms     = (uint32_t)(esp_timer_get_time() / 1000ULL),
                .encoder_count    = current_count,
                .measured_vel_cps = measured_vel,
                .target_vel_cps   = active_cmd.target_vel_cps,
                .pwm_duty_pct     = output_duty,
                .fault            = fault
            };
            xRingbufferSend(s_telem_ringbuf, &frame, sizeof(frame), 0);
        }
    }
}

/* =========================================================================
- CORE 0: TELEMETRY STREAMING & SETPOINT POLLING
- ========================================================================= */

static void telemetry_task(void *pvParameters) {
    size_t item_size = 0;
    printf("Time_ms,Encoder_Cnt,Meas_Vel_cps,Target_Vel_cps,PWM_Pct,Fault\n");

    while (1) {
        // Read potentiometer (0..4095) and map to [-60, +60] counts/sec
        int raw_adc = 0;
        adc_oneshot_read(s_adc_handle, PIN_POT_ADC_CHAN, &raw_adc);
        float target_vel = ((float)raw_adc / 4095.0f) * 120.0f - 60.0f;

        ControlCommand_t cmd = {
            .target_vel_cps = target_vel,
            .kp = 1.8f,
            .ki = 0.6f,
            .kd = 0.05f,
            .enable = true
        };
        xQueueOverwrite(s_cmd_queue, &cmd);

        // Drain telemetry ring buffer and print CSV
        TelemetryFrame_t *frame = (TelemetryFrame_t *)xRingbufferReceive(
            s_telem_ringbuf, &item_size, pdMS_TO_TICKS(50));

        if (frame != NULL && item_size == sizeof(TelemetryFrame_t)) {
            printf("%lu,%ld,%.1f,%.1f,%.1f,%u\n",
                   (unsigned long)frame->timestamp_ms,
                   (long)frame->encoder_count,
                   frame->measured_vel_cps,
                   frame->target_vel_cps,
                   frame->pwm_duty_pct,
                   frame->fault);
            vRingbufferReturnItem(s_telem_ringbuf, (void *)frame);
        }
    }
}

/* =========================================================================
- ENTRY POINT (PURE ESP-IDF)
- ========================================================================= */

void app_main(void) {
    gpio_config_t fault_cfg = {
        .pin_bit_mask = (1ULL << PIN_FAULT_IN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&fault_cfg);

    s_cmd_queue     = xQueueCreate(1, sizeof(ControlCommand_t));
    s_telem_ringbuf = xRingbufferCreate(sizeof(TelemetryFrame_t) * 32, RINGBUF_TYPE_NOSPLIT);

    init_pcnt_encoder();
    init_mcpwm_driver();
    init_potentiometer_adc();

    // Core 1: Hard real-time control
    xTaskCreatePinnedToCore(motor_control_task, "CtrlTask", 4096, NULL, configMAX_PRIORITIES - 1, NULL, 1);

    // Core 0: Telemetry & Setpoint polling
    xTaskCreatePinnedToCore(telemetry_task, "TelemTask", 4096, NULL, 5, NULL, 0);
}
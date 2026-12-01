#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_err.h"

#include "pid.h"

#define MOTOR_IN1_PIN       GPIO_NUM_17
#define MOTOR_IN2_PIN       GPIO_NUM_21
#define HALL_PIN            GPIO_NUM_1
#define BTN_PIN             GPIO_NUM_7

#define MOTOR_MODE          LEDC_LOW_SPEED_MODE
#define MOTOR_TIMER         LEDC_TIMER_2
#define MOTOR_CH_IN1        LEDC_CHANNEL_2
#define MOTOR_CH_IN2        LEDC_CHANNEL_3
#define MOTOR_FREQ_HZ       20000
#define MOTOR_DUTY_MAX      (1 << 10)
#define KICK_DUTY_PCT       100.0f
#define KICK_MS             150

#define HALL_DEBOUNCE_MS    30
#define STALL_TIMEOUT_MS    3000

#define CTRL_PERIOD_MS      100
#define PID_KP              0.08f
#define PID_KI              0.06f
#define PID_KD              0.0f
#define PID_D_ALPHA         0.3f
#define ZN_TEST             0

#define FF_DEAD_PCT         18.0f
#define FF_RPM_PER_PCT      4.06f

#define LOG_CSV             0

static const float SETPOINTS_RPM[] = { 60.0f, 90.0f, 40.0f };
#define SETPOINT_COUNT (sizeof SETPOINTS_RPM / sizeof SETPOINTS_RPM[0])

static const char *TAG = "speed";

static portMUX_TYPE      s_hall_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t  s_last_mark_us = 0;
static volatile int64_t  s_period_us = 0;
static volatile uint32_t s_marks = 0;

static void IRAM_ATTR hall_isr(void *arg)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_hall_lock);
    int64_t dt = now - s_last_mark_us;
    if (dt >= (int64_t)HALL_DEBOUNCE_MS * 1000) {
        if (s_last_mark_us != 0) {
            s_period_us = dt;
        }
        s_last_mark_us = now;
        s_marks++;
    }
    portEXIT_CRITICAL_ISR(&s_hall_lock);
}

static void hall_snapshot(uint32_t *marks, int64_t *last_us, int64_t *period_us)
{
    portENTER_CRITICAL(&s_hall_lock);
    *marks = s_marks;
    *last_us = s_last_mark_us;
    *period_us = s_period_us;
    portEXIT_CRITICAL(&s_hall_lock);
}

static void hall_init(void)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << HALL_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&c));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(HALL_PIN, hall_isr, NULL));
}

static void motor_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = MOTOR_MODE, .timer_num = MOTOR_TIMER, .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = MOTOR_FREQ_HZ, .clk_cfg = LEDC_USE_APB_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    const struct { gpio_num_t pin; ledc_channel_t ch; } outs[] = {
        { MOTOR_IN1_PIN, MOTOR_CH_IN1 }, { MOTOR_IN2_PIN, MOTOR_CH_IN2 },
    };
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {
            .gpio_num = outs[i].pin, .speed_mode = MOTOR_MODE, .channel = outs[i].ch,
            .timer_sel = MOTOR_TIMER, .duty = 0, .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
}

static void motor_set(float duty_pct)
{
    uint32_t in1 = 0, in2 = 0;
    if (duty_pct > 0.0f) {
        uint32_t d = (uint32_t)(MOTOR_DUTY_MAX * duty_pct / 100.0f);
        in1 = MOTOR_DUTY_MAX;
        in2 = MOTOR_DUTY_MAX - d;
    }
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_MODE, MOTOR_CH_IN1, in1));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_MODE, MOTOR_CH_IN1));
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_MODE, MOTOR_CH_IN2, in2));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_MODE, MOTOR_CH_IN2));
}

static volatile float s_setpoint_rpm = 0.0f;

static void button_task(void *arg)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << BTN_PIN, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&c));

    int stable = 1, count = 0;
    uint32_t idx = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));
        int level = gpio_get_level(BTN_PIN);
        if (level != stable) {
            if (++count >= 3) {
                stable = level;
                count = 0;
                if (stable == 0) {
                    idx = (idx + 1) % SETPOINT_COUNT;
                    s_setpoint_rpm = SETPOINTS_RPM[idx];
                    ESP_LOGI(TAG, "кнопка: ціль %.1f об/хв (оберт %.0f мс)",
                             SETPOINTS_RPM[idx], 60000.0f / SETPOINTS_RPM[idx]);
                }
            }
        } else {
            count = 0;
        }
    }
}

static float feedforward(float rpm)
{
    return ZN_TEST ? 0.0f : FF_DEAD_PCT + rpm / FF_RPM_PER_PCT;
}

static float estimate_rpm(int64_t now, int64_t last_us, int64_t period_us)
{
    if (last_us == 0) {
        return 0.0f;
    }
    int64_t since = now - last_us;
    if (period_us == 0) {
        return since > 0 ? 60e6f / (float)since : 0.0f;
    }
    int64_t eff = since > period_us ? since : period_us;
    return 60e6f / (float)eff;
}

static void control_task(void *arg)
{
    pid_ctrl_t pid;
    pid_init(&pid, PID_KP, ZN_TEST ? 0.0f : PID_KI, ZN_TEST ? 0.0f : PID_KD,
             0.0f, 100.0f, PID_D_ALPHA);

    s_setpoint_rpm = SETPOINTS_RPM[0];
    ESP_LOGI(TAG, "Kp=%.3f Ki=%.3f Kd=%.3f%s, ціль %.1f об/хв",
             PID_KP, ZN_TEST ? 0.0f : PID_KI, ZN_TEST ? 0.0f : PID_KD,
             ZN_TEST ? " (тест Зіглера-Ніколса: лише P)" : "", s_setpoint_rpm);

    motor_set(KICK_DUTY_PCT);
    vTaskDelay(pdMS_TO_TICKS(KICK_MS));

    int64_t start_us = esp_timer_get_time();
    uint32_t logged_marks = 0;
    bool stalled = false;
    TickType_t last = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        int64_t now = esp_timer_get_time();

        uint32_t marks;
        int64_t last_us, period_us;
        hall_snapshot(&marks, &last_us, &period_us);

        int64_t ref_us = last_us ? last_us : start_us;
        if (now - ref_us > (int64_t)STALL_TIMEOUT_MS * 1000) {
            if (!stalled) {
                motor_set(0.0f);
                pid_reset(&pid);
                stalled = true;
                ESP_LOGE(TAG, "немає мітки %d мс - заклинювання, мотор зупинено", STALL_TIMEOUT_MS);
            }
            continue;
        }

        float sp = s_setpoint_rpm;
        float rpm = estimate_rpm(now, last_us, period_us);
        pid_terms_t t;
        float duty = pid_update(&pid, sp, rpm, CTRL_PERIOD_MS / 1000.0f, feedforward(sp), &t);
        motor_set(duty);

#if LOG_CSV
        printf("%lld,%.1f,%.1f,%.1f\n", (now - start_us) / 1000, sp, rpm, duty);
#else
        if (marks != logged_marks) {
            logged_marks = marks;
            if (period_us == 0) {
                ESP_LOGI(TAG, "мітка #%lu (перший оберт - період ще невідомий)", (unsigned long)marks);
            } else {
                ESP_LOGI(TAG, "T=%4lld мс -> %5.1f об/хв | ціль %5.1f | duty %5.1f%% "
                         "(FF %4.1f P %+5.2f I %+5.2f D %+5.2f)",
                         period_us / 1000, rpm, sp, duty, t.ff, t.p, t.i, t.d);
            }
        }
#endif
    }
}

void app_main(void)
{
    motor_init();
    hall_init();
    xTaskCreate(control_task, "control_task", 4096, NULL, 6, NULL);
    xTaskCreate(button_task, "button_task", 3072, NULL, 5, NULL);
}
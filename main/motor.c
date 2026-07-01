#include "motor.h"

#include <math.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "motor";

#define MOTOR_LEFT_FWD      GPIO_NUM_4
#define MOTOR_LEFT_BWD      GPIO_NUM_5
#define MOTOR_LEFT_PWM      GPIO_NUM_6

#define MOTOR_RIGHT_FWD     GPIO_NUM_7
#define MOTOR_RIGHT_BWD     GPIO_NUM_15
#define MOTOR_RIGHT_PWM     GPIO_NUM_16

#define PWM_FREQ_HZ         10000
#define PWM_RESOLUTION      LEDC_TIMER_8_BIT
#define PWM_MAX_DUTY        255

#define LEFT_PWM_CHANNEL    LEDC_CHANNEL_0
#define RIGHT_PWM_CHANNEL   LEDC_CHANNEL_1
#define PWM_TIMER           LEDC_TIMER_0
#define PWM_MODE            LEDC_LOW_SPEED_MODE

static uint8_t s_left_duty = 0;
static uint8_t s_right_duty = 0;

static void set_pwm_duty(ledc_channel_t channel, uint32_t duty)
{
    if (channel == LEFT_PWM_CHANNEL) {
        s_left_duty = (uint8_t)duty;
    } else if (channel == RIGHT_PWM_CHANNEL) {
        s_right_duty = (uint8_t)duty;
    }
    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, channel));
}

static void set_wheel(gpio_num_t fwd, gpio_num_t bwd, ledc_channel_t pwm_ch, float speed)
{
    float abs_speed = fabsf(speed);
    if (abs_speed > 1.0f) {
        abs_speed = 1.0f;
    }

    if (speed > 0.0f) {
        gpio_set_level(fwd, 1);
        gpio_set_level(bwd, 0);
    } else if (speed < 0.0f) {
        gpio_set_level(fwd, 0);
        gpio_set_level(bwd, 1);
    } else {
        gpio_set_level(fwd, 0);
        gpio_set_level(bwd, 0);
    }

    uint32_t duty = (speed == 0.0f) ? 0 : (uint32_t)(abs_speed * PWM_MAX_DUTY);
    set_pwm_duty(pwm_ch, duty);
}

static void pwm_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = PWM_MODE,
        .duty_resolution = PWM_RESOLUTION,
        .timer_num = PWM_TIMER,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t left_ch = {
        .gpio_num = MOTOR_LEFT_PWM,
        .speed_mode = PWM_MODE,
        .channel = LEFT_PWM_CHANNEL,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config_t right_ch = {
        .gpio_num = MOTOR_RIGHT_PWM,
        .speed_mode = PWM_MODE,
        .channel = RIGHT_PWM_CHANNEL,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&left_ch));
    ESP_ERROR_CHECK(ledc_channel_config(&right_ch));
}

void motor_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << MOTOR_LEFT_FWD)
                      | (1ULL << MOTOR_LEFT_BWD)
                      | (1ULL << MOTOR_RIGHT_FWD)
                      | (1ULL << MOTOR_RIGHT_BWD),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    pwm_init();
    motor_coast();

    ESP_LOGI(TAG, "电机驱动初始化完成 (PWM %d Hz)", PWM_FREQ_HZ);
}

void motor_set(float left_speed, float right_speed)
{
    set_wheel(MOTOR_LEFT_FWD, MOTOR_LEFT_BWD, LEFT_PWM_CHANNEL, left_speed);
    set_wheel(MOTOR_RIGHT_FWD, MOTOR_RIGHT_BWD, RIGHT_PWM_CHANNEL, right_speed);
}

void motor_coast(void)
{
    motor_set(0.0f, 0.0f);
}

void motor_brake(void)
{
    gpio_set_level(MOTOR_LEFT_FWD, 1);
    gpio_set_level(MOTOR_LEFT_BWD, 1);
    gpio_set_level(MOTOR_RIGHT_FWD, 1);
    gpio_set_level(MOTOR_RIGHT_BWD, 1);
    set_pwm_duty(LEFT_PWM_CHANNEL, 0);
    set_pwm_duty(RIGHT_PWM_CHANNEL, 0);
}

void motor_get_pwm_duty(uint8_t *left_duty, uint8_t *right_duty)
{
    if (left_duty != NULL) {
        *left_duty = s_left_duty;
    }
    if (right_duty != NULL) {
        *right_duty = s_right_duty;
    }
}

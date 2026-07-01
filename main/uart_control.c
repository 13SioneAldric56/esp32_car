#include "uart_control.h"

#include <stdint.h>
#include <sys/time.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"

static const char *TAG = "uart_ctrl";

#define UART_PORT           UART_NUM_1
#define UART_TX_PIN         GPIO_NUM_13
#define UART_RX_PIN         GPIO_NUM_14
#define UART_BAUD           115200
#define UART_BUF_SIZE       256
#define CMD_TIMEOUT_MS      500
#define PWM_REPORT_MS       1000
#define PWM_MAX_DUTY        255

#define FRAME_HEAD          0xA5
#define FRAME_TAIL          0x5A

typedef enum {
    PARSE_WAIT_HEAD,
    PARSE_LEFT,
    PARSE_RIGHT,
    PARSE_TAIL,
} parse_state_t;

static bool s_link_active = false;

bool uart_control_is_active(void)
{
    return s_link_active;
}

static int64_t last_cmd_time_us(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000000LL + tv.tv_usec;
}

static float byte_to_speed(uint8_t raw)
{
    return (float)(int8_t)raw / 100.0f;
}

static void apply_frame(uint8_t left_raw, uint8_t right_raw)
{
    float left = byte_to_speed(left_raw);
    float right = byte_to_speed(right_raw);
    motor_set(left, right);
    ESP_LOGD(TAG, "L=%.2f R=%.2f (raw %d %d)", left, right,
             (int)(int8_t)left_raw, (int)(int8_t)right_raw);
}

static void parse_byte(uint8_t byte, uint8_t *left_raw, uint8_t *right_raw,
                       parse_state_t *state, int64_t *last_cmd_us, bool *cmd_received)
{
    switch (*state) {
    case PARSE_WAIT_HEAD:
        if (byte == FRAME_HEAD) {
            *state = PARSE_LEFT;
        }
        break;

    case PARSE_LEFT:
        *left_raw = byte;
        *state = PARSE_RIGHT;
        break;

    case PARSE_RIGHT:
        *right_raw = byte;
        *state = PARSE_TAIL;
        break;

    case PARSE_TAIL:
        if (byte == FRAME_TAIL) {
            apply_frame(*left_raw, *right_raw);
            *last_cmd_us = last_cmd_time_us();
            *cmd_received = true;
            s_link_active = true;
        } else if (byte == FRAME_HEAD) {
            *state = PARSE_LEFT;
            break;
        }
        *state = PARSE_WAIT_HEAD;
        break;
    }
}

static void pwm_report_task(void *arg)
{
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(PWM_REPORT_MS));
        if (!s_link_active) {
            continue;
        }

        uint8_t left_duty = 0;
        uint8_t right_duty = 0;
        motor_get_pwm_duty(&left_duty, &right_duty);

        float left_pct = left_duty * 100.0f / PWM_MAX_DUTY;
        float right_pct = right_duty * 100.0f / PWM_MAX_DUTY;
        ESP_LOGI(TAG, "L_PWM=%u (%.1f%%) R_PWM=%u (%.1f%%)",
                 left_duty, left_pct, right_duty, right_pct);
    }
}

static void uart_control_task(void *arg)
{
    uint8_t rx_buf[UART_BUF_SIZE];
    uint8_t left_raw = 0;
    uint8_t right_raw = 0;
    parse_state_t state = PARSE_WAIT_HEAD;
    int64_t last_cmd_us = 0;
    bool cmd_received = false;

    while (true) {
        int len = uart_read_bytes(UART_PORT, rx_buf, sizeof(rx_buf),
                                  pdMS_TO_TICKS(50));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                parse_byte(rx_buf[i], &left_raw, &right_raw, &state,
                           &last_cmd_us, &cmd_received);
            }
        }

        if (cmd_received) {
            int64_t elapsed_us = last_cmd_time_us() - last_cmd_us;
            if (elapsed_us > (int64_t)CMD_TIMEOUT_MS * 1000) {
                motor_coast();
                cmd_received = false;
                s_link_active = false;
                ESP_LOGI(TAG, "通信超时，进入无力模式");
            }
        }
    }
}

void uart_control_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreate(uart_control_task, "uart_ctrl", 3072, NULL, 5, NULL);
    xTaskCreate(pwm_report_task, "pwm_report", 2048, NULL, 4, NULL);

    ESP_LOGI(TAG, "UART1 就绪 (TX=%d RX=%d %d baud, 帧: A5 L R 5A)",
             UART_TX_PIN, UART_RX_PIN, UART_BAUD);
}

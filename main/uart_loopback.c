#include "uart_loopback.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "uart_lb";

#define UART_PORT       UART_NUM_1
#define UART_TX_PIN     GPIO_NUM_13
#define UART_RX_PIN     GPIO_NUM_14
#define UART_BAUD       115200
#define UART_BUF_SIZE   256

static bool uart_setup(void)
{
    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_driver_install(UART_PORT, UART_BUF_SIZE * 2, UART_BUF_SIZE * 2,
                            0, NULL, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(UART_PORT, &cfg) != ESP_OK) {
        uart_driver_delete(UART_PORT);
        return false;
    }
    if (uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(UART_PORT);
        return false;
    }

    uart_flush_input(UART_PORT);
    return true;
}

static void uart_teardown(void)
{
    uart_driver_delete(UART_PORT);
}

static bool send_and_expect(const uint8_t *tx, size_t tx_len)
{
    uint8_t rx[16];

    uart_flush_input(UART_PORT);
    if (uart_write_bytes(UART_PORT, tx, tx_len) != (int)tx_len) {
        ESP_LOGE(TAG, "发送失败");
        return false;
    }
    uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(100));

    int got = 0;
    while (got < (int)tx_len) {
        int n = uart_read_bytes(UART_PORT, rx + got, tx_len - got, pdMS_TO_TICKS(200));
        if (n <= 0) {
            break;
        }
        got += n;
    }

    if (got != (int)tx_len) {
        ESP_LOGE(TAG, "接收超时: 期望 %u 字节, 实际 %d 字节", (unsigned)tx_len, got);
        return false;
    }
    if (memcmp(tx, rx, tx_len) != 0) {
        ESP_LOGE(TAG, "数据不匹配");
        return false;
    }

    return true;
}

static void log_frame(const char *label, const uint8_t *data, size_t len)
{
    char hex[32] = {0};
    size_t pos = 0;
    for (size_t i = 0; i < len && pos + 3 < sizeof(hex); i++) {
        pos += snprintf(hex + pos, sizeof(hex) - pos, "%02X ", data[i]);
    }
    ESP_LOGI(TAG, "%s: %s", label, hex);
}

bool uart_loopback_test(void)
{
    static const uint8_t frames[][4] = {
        {0xA5, 80, 80, 0x5A},
        {0xA5, 0, 0, 0x5A},
        {0xA5, 100, 100, 0x5A},
        {0xA5, 206, 50, 0x5A},
    };

    ESP_LOGI(TAG, "开始 UART 回环测试 (TX=GPIO%d, RX=GPIO%d, 请短接 13↔14)",
             UART_TX_PIN, UART_RX_PIN);

    if (!uart_setup()) {
        ESP_LOGE(TAG, "UART 初始化失败");
        return false;
    }

    bool all_ok = true;
    for (size_t i = 0; i < sizeof(frames) / sizeof(frames[0]); i++) {
        log_frame("发送", frames[i], 4);
        if (!send_and_expect(frames[i], 4)) {
            all_ok = false;
            ESP_LOGE(TAG, "帧 #%u 回环失败", (unsigned)i);
        } else {
            ESP_LOGI(TAG, "帧 #%u 回环通过", (unsigned)i);
        }
    }

    uart_teardown();

    if (all_ok) {
        ESP_LOGI(TAG, "回环测试全部通过");
    } else {
        ESP_LOGE(TAG, "回环测试失败，请检查 GPIO13 与 GPIO14 是否已短接");
    }

    return all_ok;
}

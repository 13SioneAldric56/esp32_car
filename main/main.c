#include <inttypes.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "esp_chip_info.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"
#include "uart_control.h"
#include "uart_loopback.h"

static const char *TAG = "esp32_car";

#define STATUS_LED_GPIO GPIO_NUM_48

static void print_chip_info(void)
{
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);

    unsigned major_rev = chip_info.revision / 100;
    unsigned minor_rev = chip_info.revision % 100;

    ESP_LOGI(TAG, "芯片: %s, %d 核, 版本 v%d.%d",
             CONFIG_IDF_TARGET, chip_info.cores, major_rev, minor_rev);
    ESP_LOGI(TAG, "最小可用堆内存: %" PRIu32 " bytes", esp_get_minimum_free_heap_size());
}

static void status_led_task(void *arg)
{
    bool led_on = false;

    while (true) {
        led_on = !led_on;
        gpio_set_level(STATUS_LED_GPIO, led_on);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-S3 小车固件启动");
    print_chip_info();

    gpio_reset_pin(STATUS_LED_GPIO);
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(STATUS_LED_GPIO, 0);

    motor_init();
    uart_loopback_test();
    uart_control_init();

    xTaskCreate(status_led_task, "status_led", 2048, NULL, 5, NULL);

    ESP_LOGI(TAG, "系统就绪，等待 UART 控制帧 (A5 left right 5A, -100~100)");
}

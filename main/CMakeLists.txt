idf_component_register(SRCS "main.c" "motor.c" "uart_control.c" "uart_loopback.c"
                       PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_uart
                       INCLUDE_DIRS ".")

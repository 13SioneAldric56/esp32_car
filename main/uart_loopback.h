#pragma once

#include <stdbool.h>

/** 硬件回环测试：需将 GPIO13(TX) 与 GPIO14(RX) 短接 */
bool uart_loopback_test(void);

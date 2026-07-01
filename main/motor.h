#pragma once

#include <stdint.h>

void motor_init(void);
void motor_set(float left_speed, float right_speed);
void motor_coast(void);
void motor_brake(void);
void motor_get_pwm_duty(uint8_t *left, uint8_t *right);

#pragma once

#include <stdint.h>
#include "esp_err.h"

#define ANALYZER_PWM_HARD_CAP 80  // Hard safety ceiling out of 255 (~31% duty)

esp_err_t motor_pwm_init(void);
void      motor_pwm_drive(uint8_t motor_mask, int16_t signed_pwm_255);
void      motor_pwm_stop_all(void);

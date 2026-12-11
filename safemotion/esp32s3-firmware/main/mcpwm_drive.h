#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "safe_config.h"

esp_err_t mcpwm_drive_init(void);

// Set motor output with hardware directional limit interlock.
// signed_pwm: -1000..+1000 (positive = RPWM, negative = LPWM, 0 = active brake if enabled).
// block_neg: if true, negative PWM is forced to 0 (brake).
// block_pos: if true, positive PWM is forced to 0 (brake).
void mcpwm_drive_set(int motor, int16_t signed_pwm, bool enable, bool block_neg, bool block_pos);

// Immediate emergency cut: disables all EN pins and forces all RPWM/LPWM LOW.
void mcpwm_drive_kill_all(void);

bool mcpwm_drive_hw_estop_latched(void);
void mcpwm_drive_clear_hw_estop(void);

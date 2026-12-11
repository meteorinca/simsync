#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "safe_config.h"

void control_loop_init(void);
void control_loop_tick(void); // Called deterministically at 1 kHz on Core 1

// Thread-safe commands called from Core 0 USB protocol task
void control_cmd_estop(void);
void control_cmd_clear_faults(void);
void control_cmd_set_targets(const uint16_t targets[SAFEMOTION_NUM_MOTORS]);
void control_cmd_enable_mask(uint8_t mask, bool hold_current);
bool control_cmd_open_loop(uint8_t motor, int16_t pwm, uint16_t dur_ms);
bool control_cmd_backoff_limit(uint8_t motor, uint16_t pwm_mag, uint16_t dur_ms);
void control_cmd_set_motor_cfg(uint8_t motor, const sm_motor_cfg_t *cfg);
void control_cmd_get_motor_cfg(uint8_t motor, sm_motor_cfg_t *out);
void control_cmd_set_dof(uint8_t dof);
void control_cmd_ping(void);
void control_cmd_request_nvs_save(void);
bool control_consume_nvs_save_request(sm_motor_cfg_t out_cfgs[SAFEMOTION_NUM_MOTORS], uint8_t *out_dof);

void control_get_telemetry(sm_telemetry_t *out);

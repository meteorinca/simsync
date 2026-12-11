#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "safe_config.h"

esp_err_t nvs_store_init(void);
bool      nvs_store_load(sm_motor_cfg_t cfgs[SAFEMOTION_NUM_MOTORS], uint8_t *dof_mode);
esp_err_t nvs_store_save(const sm_motor_cfg_t cfgs[SAFEMOTION_NUM_MOTORS], uint8_t dof_mode);

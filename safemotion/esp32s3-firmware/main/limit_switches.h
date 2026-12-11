#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "safe_config.h"

typedef struct {
    bool min_triggered[SAFEMOTION_NUM_MOTORS];
    bool max_triggered[SAFEMOTION_NUM_MOTORS];
    bool both_fault[SAFEMOTION_NUM_MOTORS];
    bool estop_hw;
} limit_state_t;

esp_err_t limit_switches_init(void);
void      limit_switches_sample(limit_state_t *out);
bool      limit_switches_is_min(int motor);
bool      limit_switches_is_max(int motor);
bool      limit_switches_is_estop(void);

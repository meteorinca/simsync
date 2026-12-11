#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "direct_adc.h"

typedef struct {
    uint16_t pot[ANALYZER_NUM_MOTORS];       // 0..4092 native 12-bit from Arduino bridge
    bool     pot_valid[ANALYZER_NUM_MOTORS]; // Not pinned to 0V/5V rail
    bool     link_alive;                     // Fresh valid frame within 25 ms
    uint16_t age_ms;
    uint16_t rx_hz;
    uint32_t total_frames;
    uint32_t crc_errors;
    uint32_t seq_drops;
} arduino_link_state_t;

esp_err_t arduino_link_init(void);
void      arduino_link_poll(void);
void      arduino_link_reset_counters(void);
void      arduino_link_get_state(arduino_link_state_t *out);

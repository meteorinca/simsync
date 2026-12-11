#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "safe_config.h"

typedef struct {
    uint16_t pot[SAFEMOTION_NUM_MOTORS];
    bool     pot_valid[SAFEMOTION_NUM_MOTORS];
    bool     link_alive;
    uint16_t age_ms;
    uint16_t rx_hz;
    uint16_t crc_errors;
    uint16_t noise_rms_x100[SAFEMOTION_NUM_MOTORS];
    uint16_t noise_p2p[SAFEMOTION_NUM_MOTORS];
} pot_uart_snapshot_t;

esp_err_t pot_uart_init(void);
void      pot_uart_poll(void); // Non-blocking drain; safe to call at 1 kHz from Core 1
void      pot_uart_get_snapshot(pot_uart_snapshot_t *out);

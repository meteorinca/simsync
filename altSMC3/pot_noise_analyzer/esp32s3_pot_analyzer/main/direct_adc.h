#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define ANALYZER_NUM_MOTORS 3

typedef struct {
    float    trimmed_12[ANALYZER_NUM_MOTORS];    // 24x GDMA outlier-trimmed + eFuse calibrated (0..4095)
    float    raw_single_12[ANALYZER_NUM_MOTORS]; // Single unaveraged DMA sample, calibrated (0..4095)
    float    mv[ANALYZER_NUM_MOTORS];            // Calibrated millivolts (trimmed)
    uint16_t burst_p2p[ANALYZER_NUM_MOTORS];     // Raw p2p within this 1 ms DMA burst
    uint16_t sample_count[ANALYZER_NUM_MOTORS];  // DMA samples collected in this 1 ms tick
    bool     cali_active[ANALYZER_NUM_MOTORS];
    bool     overflow;
} direct_adc_sample_t;

esp_err_t direct_adc_init(void);
void      direct_adc_read(direct_adc_sample_t *out);
void      direct_adc_flush(void);

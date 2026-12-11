#include "direct_adc.h"

#include <string.h>
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "direct_adc";

// 72 kSPS across 3 channels = 24 kSPS/ch -> 24 samples/ch per 1 ms tick = 72 conversions = 288 bytes.
#define ADC_FRAME_BYTES     288
#define ADC_POOL_BYTES      (ADC_FRAME_BYTES * 8)
#define ADC_READ_BUF_BYTES  (ADC_FRAME_BYTES * 4)
#define ADC_MAX_PER_CH      64

// ESP32-S3 ADC_ATTEN_DB_12 accurate calibrated full-scale voltage (mV)
#define ADC_FULL_SCALE_MV   3150.0f

static adc_continuous_handle_t s_adc_handle = NULL;
static adc_cali_handle_t       s_cali_handle[ANALYZER_NUM_MOTORS] = { NULL };
static bool                    s_cali_ok[ANALYZER_NUM_MOTORS] = { false };

static const adc_channel_t s_channels[ANALYZER_NUM_MOTORS] = {
    (adc_channel_t)CONFIG_ANALYZER_M1_ADC_CH,
    (adc_channel_t)CONFIG_ANALYZER_M2_ADC_CH,
    (adc_channel_t)CONFIG_ANALYZER_M3_ADC_CH,
};

static int8_t  s_ch_to_motor[10];
static float   s_last_trimmed[ANALYZER_NUM_MOTORS] = { 2048.0f, 2048.0f, 2048.0f };
static float   s_last_single[ANALYZER_NUM_MOTORS]  = { 2048.0f, 2048.0f, 2048.0f };
static float   s_last_mv[ANALYZER_NUM_MOTORS]      = { 1575.0f, 1575.0f, 1575.0f };
static volatile bool s_pool_ovf = false;

static bool IRAM_ATTR on_pool_ovf_cb(adc_continuous_handle_t handle,
                                     const adc_continuous_evt_data_t *edata,
                                     void *user_data) {
    (void)handle; (void)edata; (void)user_data;
    s_pool_ovf = true;
    return false;
}

static inline float raw_to_mv(int m, int raw) {
    if (raw < 0) raw = 0;
    if (raw > 4095) raw = 4095;
    if (s_cali_ok[m]) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(s_cali_handle[m], raw, &mv) == ESP_OK) {
            return (float)mv;
        }
    }
    return ((float)raw / 4095.0f) * ADC_FULL_SCALE_MV;
}

static inline float avg_raw_to_mv(int m, float avg_raw) {
    int lo = (int)avg_raw;
    if (lo < 0) lo = 0;
    if (lo > 4095) lo = 4095;
    int hi = (lo < 4095) ? (lo + 1) : 4095;
    float frac = avg_raw - (float)lo;
    float mv_lo = raw_to_mv(m, lo);
    float mv_hi = raw_to_mv(m, hi);
    return mv_lo + frac * (mv_hi - mv_lo);
}

static inline float mv_to_12bit(float mv) {
    float v = (mv / ADC_FULL_SCALE_MV) * 4095.0f;
    if (v < 0.0f) v = 0.0f;
    if (v > 4095.0f) v = 4095.0f;
    return v;
}

esp_err_t direct_adc_init(void) {
    for (int i = 0; i < 10; ++i) s_ch_to_motor[i] = -1;
    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        s_ch_to_motor[(int)s_channels[m]] = (int8_t)m;
    }

    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t cfg = {
            .unit_id  = ADC_UNIT_1,
            .chan     = s_channels[m],
            .atten    = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        if (adc_cali_create_scheme_curve_fitting(&cfg, &s_cali_handle[m]) == ESP_OK) {
            s_cali_ok[m] = true;
        } else {
            s_cali_ok[m] = false;
        }
#endif
    }

    adc_continuous_handle_cfg_t hdl_cfg = {
        .max_store_buf_size = ADC_POOL_BYTES,
        .conv_frame_size    = ADC_FRAME_BYTES,
        .flags = { .flush_pool = 1 },
    };
    esp_err_t err = adc_continuous_new_handle(&hdl_cfg, &s_adc_handle);
    if (err != ESP_OK) return err;

    adc_digi_pattern_config_t patterns[ANALYZER_NUM_MOTORS];
    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        patterns[m].atten     = ADC_ATTEN_DB_12;
        patterns[m].channel   = s_channels[m] & 0x7F;
        patterns[m].unit      = ADC_UNIT_1;
        patterns[m].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
    }

    adc_continuous_config_t dig_cfg = {
        .pattern_num    = ANALYZER_NUM_MOTORS,
        .adc_pattern    = patterns,
        .sample_freq_hz = CONFIG_ANALYZER_ADC_SAMPLE_RATE_HZ,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    err = adc_continuous_config(s_adc_handle, &dig_cfg);
    if (err != ESP_OK) return err;

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = NULL,
        .on_pool_ovf  = on_pool_ovf_cb,
    };
    ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(s_adc_handle, &cbs, NULL));
    ESP_ERROR_CHECK(adc_continuous_start(s_adc_handle));

    ESP_LOGI(TAG, "Direct ADC1 GDMA @ %d Hz (%d Hz/ch) on CH%d/CH%d/CH%d",
             CONFIG_ANALYZER_ADC_SAMPLE_RATE_HZ,
             CONFIG_ANALYZER_ADC_SAMPLE_RATE_HZ / ANALYZER_NUM_MOTORS,
             CONFIG_ANALYZER_M1_ADC_CH, CONFIG_ANALYZER_M2_ADC_CH, CONFIG_ANALYZER_M3_ADC_CH);
    return ESP_OK;
}

void direct_adc_flush(void) {
    static uint8_t trash[ADC_READ_BUF_BYTES];
    uint32_t out_len = 0;
    for (int i = 0; i < 8; ++i) {
        if (adc_continuous_read(s_adc_handle, trash, sizeof(trash), &out_len, 0) != ESP_OK || out_len == 0) {
            break;
        }
    }
    s_pool_ovf = false;
}

void direct_adc_read(direct_adc_sample_t *out) {
    static uint8_t dma_buf[ADC_READ_BUF_BYTES];

    uint32_t sum[ANALYZER_NUM_MOTORS]  = { 0 };
    uint16_t cnt[ANALYZER_NUM_MOTORS]  = { 0 };
    uint16_t min1[ANALYZER_NUM_MOTORS] = { 4095, 4095, 4095 };
    uint16_t min2[ANALYZER_NUM_MOTORS] = { 4095, 4095, 4095 };
    uint16_t max1[ANALYZER_NUM_MOTORS] = { 0, 0, 0 };
    uint16_t max2[ANALYZER_NUM_MOTORS] = { 0, 0, 0 };
    uint16_t last_raw[ANALYZER_NUM_MOTORS] = { 0, 0, 0 };

    for (int pass = 0; pass < 3; ++pass) {
        uint32_t out_len = 0;
        esp_err_t err = adc_continuous_read(s_adc_handle, dma_buf, sizeof(dma_buf), &out_len, 0);
        if (err != ESP_OK || out_len == 0) break;

        uint32_t n = out_len / SOC_ADC_DIGI_RESULT_BYTES;
        const adc_digi_output_data_t *items = (const adc_digi_output_data_t *)dma_buf;
        for (uint32_t i = 0; i < n; ++i) {
            uint32_t unit = items[i].type2.unit;
            uint32_t ch   = items[i].type2.channel;
            uint16_t raw  = (uint16_t)items[i].type2.data;
            if (unit != 0 || ch >= 10) continue;

            int8_t m = s_ch_to_motor[ch];
            if (m < 0 || cnt[m] >= ADC_MAX_PER_CH) continue;

            sum[m] += raw;
            last_raw[m] = raw;

            if (raw <= min1[m]) {
                min2[m] = min1[m];
                min1[m] = raw;
            } else if (raw < min2[m]) {
                min2[m] = raw;
            }

            if (raw >= max1[m]) {
                max2[m] = max1[m];
                max1[m] = raw;
            } else if (raw > max2[m]) {
                max2[m] = raw;
            }

            cnt[m]++;
        }
        if (out_len < sizeof(dma_buf)) break;
    }

    out->overflow = s_pool_ovf;
    s_pool_ovf = false;

    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        out->cali_active[m]  = s_cali_ok[m];
        out->sample_count[m] = cnt[m];

        if (cnt[m] == 0) {
            out->trimmed_12[m]    = s_last_trimmed[m];
            out->raw_single_12[m] = s_last_single[m];
            out->mv[m]            = s_last_mv[m];
            out->burst_p2p[m]     = 0;
            continue;
        }

        // Outlier-trimmed mean: drop 2 min + 2 max when >= 8 samples, else drop 1 min + 1 max when >= 4
        float avg_raw;
        if (cnt[m] >= 8) {
            uint32_t tsum = sum[m] - min1[m] - min2[m] - max1[m] - max2[m];
            avg_raw = (float)tsum / (float)(cnt[m] - 4);
        } else if (cnt[m] >= 4) {
            uint32_t tsum = sum[m] - min1[m] - max1[m];
            avg_raw = (float)tsum / (float)(cnt[m] - 2);
        } else {
            avg_raw = (float)sum[m] / (float)cnt[m];
        }

        float mv_trimmed = avg_raw_to_mv(m, avg_raw);
        float mv_single  = raw_to_mv(m, last_raw[m]);

        s_last_mv[m]      = mv_trimmed;
        s_last_trimmed[m] = mv_to_12bit(mv_trimmed);
        s_last_single[m]  = mv_to_12bit(mv_single);

        out->mv[m]            = s_last_mv[m];
        out->trimmed_12[m]    = s_last_trimmed[m];
        out->raw_single_12[m] = s_last_single[m];
        out->burst_p2p[m]     = (max1[m] >= min1[m]) ? (max1[m] - min1[m]) : 0;
    }
}

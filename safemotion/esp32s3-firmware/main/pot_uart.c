#include "pot_uart.h"

#include <math.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "pot_uart";

#define POT_UART_PORT       UART_NUM_1
#define POT_FRAME_LEN       12
#define POT_TIMEOUT_US      20000LL   // 20 ms staleness watchdog -> immediate fault!
#define NOISE_WIN_SIZE      64

static uint8_t  s_frame_buf[POT_FRAME_LEN];
static uint8_t  s_frame_idx = 0;

static uint16_t s_pot[SAFEMOTION_NUM_MOTORS] = { SAFEMOTION_POT_MID, SAFEMOTION_POT_MID, SAFEMOTION_POT_MID };
static bool     s_pot_valid[SAFEMOTION_NUM_MOTORS] = { false, false, false };
static int64_t  s_last_rx_us = 0;
static bool     s_has_rx = false;
static uint16_t s_crc_err = 0;
static uint32_t s_rx_count_sec = 0;
static uint16_t s_rx_hz = 0;
static int64_t  s_last_rate_us = 0;

// Rolling noise estimator (64-sample window)
static uint16_t s_win[SAFEMOTION_NUM_MOTORS][NOISE_WIN_SIZE];
static uint8_t  s_win_pos = 0;
static bool     s_win_full = false;
static uint16_t s_noise_rms_x100[SAFEMOTION_NUM_MOTORS];
static uint16_t s_noise_p2p[SAFEMOTION_NUM_MOTORS];

static void update_noise_stats(void) {
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        s_win[m][s_win_pos] = s_pot[m];
    }
    s_win_pos++;
    if (s_win_pos >= NOISE_WIN_SIZE) {
        s_win_pos = 0;
        s_win_full = true;
    }

    if (!s_win_full && s_win_pos < 8) return;
    int n = s_win_full ? NOISE_WIN_SIZE : s_win_pos;

    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        float sum = 0.0f;
        uint16_t mn = 65535, mx = 0;
        for (int i = 0; i < n; ++i) {
            uint16_t v = s_win[m][i];
            sum += (float)v;
            if (v < mn) mn = v;
            if (v > mx) mx = v;
        }
        float mean = sum / (float)n;
        float var = 0.0f;
        for (int i = 0; i < n; ++i) {
            float d = (float)s_win[m][i] - mean;
            var += d * d;
        }
        float rms = sqrtf(var / (float)n);
        uint32_t rms100 = (uint32_t)(rms * 100.0f + 0.5f);
        s_noise_rms_x100[m] = (rms100 > 65535U) ? 65535U : (uint16_t)rms100;
        s_noise_p2p[m] = mx - mn;
    }
}

esp_err_t pot_uart_init(void) {
    uart_config_t cfg = {
        .baud_rate  = CONFIG_SAFEMOTION_POT_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(POT_UART_PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(POT_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(POT_UART_PORT,
                                 CONFIG_SAFEMOTION_POT_UART_TX_GPIO,
                                 CONFIG_SAFEMOTION_POT_UART_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    s_last_rate_us = esp_timer_get_time();
    ESP_LOGI(TAG, "Arduino wired pot link initialized on UART1 RX=GPIO%d @ %d baud",
             CONFIG_SAFEMOTION_POT_UART_RX_GPIO, CONFIG_SAFEMOTION_POT_UART_BAUD);
    return ESP_OK;
}

static void process_byte(uint8_t b, int64_t now_us) {
    if (s_frame_idx == 0) {
        if (b == 0xAA) s_frame_buf[s_frame_idx++] = b;
        return;
    }
    if (s_frame_idx == 1) {
        if (b == 0x55) {
            s_frame_buf[s_frame_idx++] = b;
        } else {
            s_frame_idx = (b == 0xAA) ? 1 : 0;
        }
        return;
    }

    s_frame_buf[s_frame_idx++] = b;
    if (s_frame_idx < POT_FRAME_LEN) return;
    s_frame_idx = 0;

    uint16_t expected_crc = sm_crc16(&s_frame_buf[2], 8);
    uint16_t rx_crc = (uint16_t)s_frame_buf[10] | ((uint16_t)s_frame_buf[11] << 8);
    if (expected_crc != rx_crc) {
        s_crc_err++;
        return;
    }

    uint8_t flags = s_frame_buf[3];
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        uint16_t raw = (uint16_t)s_frame_buf[4 + m * 2] | ((uint16_t)s_frame_buf[5 + m * 2] << 8);
        if (raw > SAFEMOTION_POT_MAX) raw = SAFEMOTION_POT_MAX;
        s_pot[m] = raw;
        s_pot_valid[m] = ((flags & (1U << m)) != 0);
    }

    s_last_rx_us = now_us;
    s_has_rx = true;
    s_rx_count_sec++;
    update_noise_stats();
}

void pot_uart_poll(void) {
    uint8_t rx[64];
    int64_t now_us = esp_timer_get_time();

    int n = uart_read_bytes(POT_UART_PORT, rx, sizeof(rx), 0);
    for (int i = 0; i < n; ++i) {
        process_byte(rx[i], now_us);
    }

    if (now_us - s_last_rate_us >= 1000000LL) {
        s_rx_hz = (s_rx_count_sec > 65535U) ? 65535U : (uint16_t)s_rx_count_sec;
        s_rx_count_sec = 0;
        s_last_rate_us = now_us;
    }
}

void pot_uart_get_snapshot(pot_uart_snapshot_t *out) {
    int64_t now_us = esp_timer_get_time();
    int64_t age_us = s_has_rx ? (now_us - s_last_rx_us) : 9999999LL;

    out->link_alive = s_has_rx && (age_us <= POT_TIMEOUT_US);
    int64_t age_ms = age_us / 1000LL;
    out->age_ms = (age_ms > 65535LL) ? 65535U : (uint16_t)age_ms;
    out->rx_hz = s_rx_hz;
    out->crc_errors = s_crc_err;

    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        out->pot[m] = s_pot[m];
        out->pot_valid[m] = s_pot_valid[m];
        out->noise_rms_x100[m] = s_noise_rms_x100[m];
        out->noise_p2p[m] = s_noise_p2p[m];
    }
}

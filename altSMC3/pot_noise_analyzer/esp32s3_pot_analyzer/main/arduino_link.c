#include "arduino_link.h"

#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "arduino_link";

#define ARDUINO_UART_PORT   UART_NUM_1
#define ARDUINO_FRAME_LEN   12
#define ARDUINO_TIMEOUT_US  25000LL // 25 ms staleness threshold

static uint8_t  s_buf[ARDUINO_FRAME_LEN];
static uint8_t  s_idx = 0;

static uint16_t s_pot[ANALYZER_NUM_MOTORS] = { 2046, 2046, 2046 };
static bool     s_valid[ANALYZER_NUM_MOTORS] = { false, false, false };
static int64_t  s_last_rx_us = 0;
static bool     s_has_rx = false;
static uint8_t  s_last_seq = 0;
static bool     s_has_seq = false;

static uint32_t s_total_frames = 0;
static uint32_t s_crc_err = 0;
static uint32_t s_seq_drops = 0;

static uint32_t s_rate_cnt = 0;
static uint16_t s_rx_hz = 0;
static int64_t  s_rate_us = 0;

static uint16_t crc16_ccitt(const uint8_t *data, uint8_t len) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; ++i) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

esp_err_t arduino_link_init(void) {
    uart_config_t cfg = {
        .baud_rate  = CONFIG_ANALYZER_ARDUINO_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(ARDUINO_UART_PORT, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(ARDUINO_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(ARDUINO_UART_PORT,
                                 CONFIG_ANALYZER_ARDUINO_TX_GPIO,
                                 CONFIG_ANALYZER_ARDUINO_RX_GPIO,
                                 UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));

    s_rate_us = esp_timer_get_time();
    ESP_LOGI(TAG, "Arduino UART1 RX=GPIO%d @ %d baud ready",
             CONFIG_ANALYZER_ARDUINO_RX_GPIO, CONFIG_ANALYZER_ARDUINO_BAUD);
    return ESP_OK;
}

void arduino_link_reset_counters(void) {
    s_total_frames = 0;
    s_crc_err = 0;
    s_seq_drops = 0;
    s_has_seq = false;
}

static void process_byte(uint8_t b, int64_t now_us) {
    if (s_idx == 0) {
        if (b == 0xAA) s_buf[s_idx++] = b;
        return;
    }
    if (s_idx == 1) {
        if (b == 0x55) {
            s_buf[s_idx++] = b;
        } else {
            s_idx = (b == 0xAA) ? 1 : 0;
        }
        return;
    }

    s_buf[s_idx++] = b;
    if (s_idx < ARDUINO_FRAME_LEN) return;
    s_idx = 0;

    uint16_t expected = crc16_ccitt(&s_buf[2], 8);
    uint16_t rx_crc   = (uint16_t)s_buf[10] | ((uint16_t)s_buf[11] << 8);
    if (expected != rx_crc) {
        s_crc_err++;
        return;
    }

    uint8_t seq   = s_buf[2];
    uint8_t flags = s_buf[3];

    if (s_has_seq) {
        uint8_t diff = (uint8_t)(seq - s_last_seq);
        if (diff > 1) {
            s_seq_drops += (uint32_t)(diff - 1);
        }
    }
    s_last_seq = seq;
    s_has_seq = true;

    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        uint16_t raw = (uint16_t)s_buf[4 + m * 2] | ((uint16_t)s_buf[5 + m * 2] << 8);
        if (raw > 4095) raw = 4095;
        s_pot[m]   = raw;
        s_valid[m] = ((flags & (1U << m)) != 0);
    }

    s_last_rx_us = now_us;
    s_has_rx = true;
    s_total_frames++;
    s_rate_cnt++;
}

void arduino_link_poll(void) {
    uint8_t rx[128];
    int64_t now_us = esp_timer_get_time();

    int n = uart_read_bytes(ARDUINO_UART_PORT, rx, sizeof(rx), 0);
    for (int i = 0; i < n; ++i) {
        process_byte(rx[i], now_us);
    }

    if (now_us - s_rate_us >= 1000000LL) {
        s_rx_hz = (s_rate_cnt > 65535U) ? 65535U : (uint16_t)s_rate_cnt;
        s_rate_cnt = 0;
        s_rate_us = now_us;
    }
}

void arduino_link_get_state(arduino_link_state_t *out) {
    int64_t now_us = esp_timer_get_time();
    int64_t age_us = s_has_rx ? (now_us - s_last_rx_us) : 9999999LL;

    out->link_alive   = s_has_rx && (age_us <= ARDUINO_TIMEOUT_US);
    int64_t age_ms    = age_us / 1000LL;
    out->age_ms       = (age_ms > 65535LL) ? 65535U : (uint16_t)age_ms;
    out->rx_hz        = s_rx_hz;
    out->total_frames = s_total_frames;
    out->crc_errors   = s_crc_err;
    out->seq_drops    = s_seq_drops;

    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        out->pot[m]       = s_pot[m];
        out->pot_valid[m] = s_valid[m];
    }
}

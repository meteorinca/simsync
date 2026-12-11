#include "usb_protocol.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "safe_config.h"
#include "control_loop.h"
#include "nvs_store.h"

static const char *TAG = "usb_proto";

#define MAX_PAYLOAD_LEN 128

static uint16_t s_stream_hz = 100; // Default 100 Hz telemetry stream to Go webapp

static void send_frame(uint8_t cmd, const void *payload, uint8_t len) {
    uint8_t buf[4 + MAX_PAYLOAD_LEN + 2];
    if (len > MAX_PAYLOAD_LEN) return;
    buf[0] = SM_USB_SYNC0;
    buf[1] = SM_USB_SYNC1;
    buf[2] = cmd;
    buf[3] = len;
    if (len > 0 && payload != NULL) {
        memcpy(&buf[4], payload, len);
    }
    uint16_t crc = sm_crc16(&buf[2], (uint16_t)(2 + len));
    buf[4 + len]     = (uint8_t)(crc & 0xFF);
    buf[4 + len + 1] = (uint8_t)(crc >> 8);
    usb_serial_jtag_write_bytes(buf, 6 + len, pdMS_TO_TICKS(5));
}

static void send_ack(uint8_t cmd, uint8_t status) {
    uint8_t p[2] = { cmd, status };
    send_frame(SM_PKT_ACK, p, 2);
}

static void handle_command(uint8_t cmd, const uint8_t *p, uint8_t len) {
    switch (cmd) {
        case SM_CMD_ESTOP:
            control_cmd_estop();
            send_ack(cmd, 0);
            break;

        case SM_CMD_CLEAR_FAULTS:
            control_cmd_clear_faults();
            send_ack(cmd, 0);
            break;

        case SM_CMD_SET_TARGETS:
            if (len == 6) {
                uint16_t t[3];
                memcpy(t, p, 6);
                control_cmd_set_targets(t);
            }
            break;

        case SM_CMD_ENABLE_MASK:
            if (len == 2) {
                control_cmd_enable_mask(p[0], p[1] != 0);
                send_ack(cmd, 0);
            }
            break;

        case SM_CMD_OPEN_LOOP:
            if (len >= 5) {
                uint8_t motor = p[0];
                int16_t pwm = (int16_t)((uint16_t)p[1] | ((uint16_t)p[2] << 8));
                uint16_t dur_ms = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
                bool ok = control_cmd_open_loop(motor, pwm, dur_ms);
                send_ack(cmd, ok ? 0 : 1);
            }
            break;

        case SM_CMD_BACKOFF_LIMIT:
            if (len >= 5) {
                uint8_t motor = p[0];
                uint16_t mag = (uint16_t)p[1] | ((uint16_t)p[2] << 8);
                uint16_t dur_ms = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
                bool ok = control_cmd_backoff_limit(motor, mag, dur_ms);
                send_ack(cmd, ok ? 0 : 1);
            }
            break;

        case SM_CMD_SET_MOTOR_CFG:
            if (len == 1 + sizeof(sm_motor_cfg_t)) {
                sm_motor_cfg_t cfg;
                memcpy(&cfg, &p[1], sizeof(cfg));
                control_cmd_set_motor_cfg(p[0], &cfg);
                send_ack(cmd, 0);
            }
            break;

        case SM_CMD_GET_MOTOR_CFG:
            if (len == 1 && p[0] < SAFEMOTION_NUM_MOTORS) {
                uint8_t rsp[1 + sizeof(sm_motor_cfg_t)];
                rsp[0] = p[0];
                sm_motor_cfg_t cfg;
                control_cmd_get_motor_cfg(p[0], &cfg);
                memcpy(&rsp[1], &cfg, sizeof(cfg));
                send_frame(SM_PKT_MOTOR_CFG, rsp, sizeof(rsp));
            }
            break;

        case SM_CMD_SAVE_NVS:
            control_cmd_request_nvs_save();
            send_ack(cmd, 0);
            break;

        case SM_CMD_SET_STREAM_HZ:
            if (len == 2) {
                uint16_t hz = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
                if (hz > 200) hz = 200;
                s_stream_hz = hz;
                send_ack(cmd, 0);
            }
            break;

        case SM_CMD_SET_DOF:
            if (len == 1) {
                control_cmd_set_dof(p[0]);
                send_ack(cmd, 0);
            }
            break;

        case SM_CMD_PING:
            control_cmd_ping();
            break;

        default:
            send_ack(cmd, 0xFF);
            break;
    }
}

esp_err_t usb_protocol_init(void) {
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 1024,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    ESP_LOGI(TAG, "Native USB Serial/JTAG binary protocol initialized");
    return ESP_OK;
}

void usb_protocol_task(void *arg) {
    (void)arg;
    uint8_t rx_chunk[128];
    uint8_t frame[4 + MAX_PAYLOAD_LEN + 2];
    uint16_t fpos = 0;
    uint16_t expected = 0;

    int64_t last_telem_us = esp_timer_get_time();

    while (1) {
        int n = usb_serial_jtag_read_bytes(rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(2));
        for (int i = 0; i < n; ++i) {
            uint8_t b = rx_chunk[i];
            if (fpos == 0) {
                if (b == SM_USB_SYNC0) frame[fpos++] = b;
                continue;
            }
            if (fpos == 1) {
                if (b == SM_USB_SYNC1) {
                    frame[fpos++] = b;
                } else {
                    fpos = (b == SM_USB_SYNC0) ? 1 : 0;
                }
                continue;
            }
            frame[fpos++] = b;
            if (fpos == 4) {
                uint8_t plen = frame[3];
                if (plen > MAX_PAYLOAD_LEN) {
                    fpos = 0;
                    continue;
                }
                expected = (uint16_t)(6 + plen);
            }
            if (fpos >= 4 && fpos == expected) {
                uint8_t plen = frame[3];
                uint16_t calc_crc = sm_crc16(&frame[2], (uint16_t)(2 + plen));
                uint16_t rx_crc   = (uint16_t)frame[4 + plen] | ((uint16_t)frame[5 + plen] << 8);
                if (calc_crc == rx_crc) {
                    handle_command(frame[2], &frame[4], plen);
                }
                fpos = 0;
                expected = 0;
            }
        }

        // Off-core NVS save (never stalls Core 1!)
        sm_motor_cfg_t cfgs[SAFEMOTION_NUM_MOTORS];
        uint8_t dof = 2;
        if (control_consume_nvs_save_request(cfgs, &dof)) {
            nvs_store_save(cfgs, dof);
        }

        // Stream periodic telemetry
        if (s_stream_hz > 0) {
            int64_t now = esp_timer_get_time();
            int64_t period_us = 1000000LL / (int64_t)s_stream_hz;
            if (now - last_telem_us >= period_us) {
                last_telem_us = now;
                sm_telemetry_t telem;
                control_get_telemetry(&telem);
                send_frame(SM_PKT_TELEMETRY, &telem, sizeof(telem));
            }
        }
    }
}

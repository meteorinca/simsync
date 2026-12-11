#pragma once

#include <stdint.h>
#include <stdbool.h>

#define SAFEMOTION_NUM_MOTORS    3
#define SAFEMOTION_POT_MAX       4092U   // 4x summed 10-bit AVR ADC (0..4092)
#define SAFEMOTION_POT_MID       2046U
#define SAFEMOTION_PWM_SCALE     1000    // Signed PWM command -1000..+1000 (-100.0%..+100.0%)

// USB Binary Framing: [0x53 'S'][0x4D 'M'][cmd][len][payload...][crc16_lo][crc16_hi]
#define SM_USB_SYNC0             0x53U
#define SM_USB_SYNC1             0x4DU

// Host -> ESP32-S3 Commands
enum {
    SM_CMD_ESTOP           = 0x01, // Immediate disable & latch fault (0 bytes)
    SM_CMD_CLEAR_FAULTS    = 0x02, // Clear latched faults (motors remain disabled) (0 bytes)
    SM_CMD_SET_TARGETS     = 0x03, // uint16 t[3] (6 bytes) -> closed-loop targets
    SM_CMD_ENABLE_MASK     = 0x04, // uint8 mask (bit0..2), uint8 mode (1=hold+enable) (2 bytes)
    SM_CMD_OPEN_LOOP       = 0x05, // uint8 motor, int16 pwm (-250..+250), uint16 dur_ms, uint8 allow_into_limit (6 bytes)
    SM_CMD_SET_MOTOR_CFG   = 0x06, // uint8 motor + sm_motor_cfg_t
    SM_CMD_GET_MOTOR_CFG   = 0x07, // uint8 motor (1 byte) -> replies with SM_RSP_MOTOR_CFG
    SM_CMD_SAVE_NVS        = 0x08, // Save all motor configs to NVS (0 bytes)
    SM_CMD_SET_STREAM_HZ   = 0x09, // uint16 hz (0..200) (2 bytes)
    SM_CMD_SET_DOF         = 0x0A, // uint8 dof (2 or 3) (1 byte)
    SM_CMD_BACKOFF_LIMIT   = 0x0B, // uint8 motor, int16 pwm_mag (30..150), uint16 dur_ms (5 bytes)
    SM_CMD_PING            = 0x0F, // Heartbeat (0 bytes)
};

// ESP32-S3 -> Host Packets
enum {
    SM_PKT_TELEMETRY       = 0x81, // Periodic full state telemetry
    SM_PKT_MOTOR_CFG       = 0x82, // Response to GET_MOTOR_CFG
    SM_PKT_ACK             = 0x83, // uint8 cmd, uint8 status (0=OK, non-zero=err)
};

// Fault Bitmask (per-motor or global)
enum {
    SM_FAULT_NONE          = 0,
    SM_FAULT_ESTOP_HW      = (1U << 0), // Physical E-Stop triggered
    SM_FAULT_ESTOP_SW      = (1U << 1), // Software E-Stop from host
    SM_FAULT_POT_TIMEOUT   = (1U << 2), // Arduino wired pot link silent > 20 ms
    SM_FAULT_POT_RAIL      = (1U << 3), // Pot reading pinned to 0 or max rail (broken wire)
    SM_FAULT_LIMIT_MIN     = (1U << 4), // MIN limit switch triggered
    SM_FAULT_LIMIT_MAX     = (1U << 5), // MAX limit switch triggered
    SM_FAULT_LIMIT_BOTH    = (1U << 6), // Both MIN & MAX switches triggered (wiring fault!)
    SM_FAULT_WRONG_WAY     = (1U << 7), // Motor moved opposite to commanded direction!
    SM_FAULT_STALL         = (1U << 8), // High PWM applied with zero pot movement!
    SM_FAULT_HOST_TIMEOUT  = (1U << 9), // Host heartbeat silent > 1500 ms while enabled
};

// Per-motor runtime operating mode
enum {
    SM_MODE_DISABLED       = 0,
    SM_MODE_CLOSED_LOOP    = 1,
    SM_MODE_OPEN_LOOP      = 2, // Strictly PWM-capped & time-limited crawl for auto-calibration
    SM_MODE_BACKOFF        = 3, // Gentle move strictly AWAY from an active limit switch
};

// Persistent per-motor configuration (64 bytes, packed LE)
typedef struct __attribute__((packed)) {
    float    kp;               // Proportional gain (PWM units per pot count, e.g. 0.4 .. 8.0)
    float    kd;               // Derivative gain (PWM units per count/sec, e.g. 0.0 .. 0.15)
    float    lpf_hz;           // 2nd-order Butterworth feedback LPF cutoff Hz (0 = off, 10..150)
    float    hpf_hz;           // Derivative HPF cutoff Hz (0 = off, 0.5..40)
    float    d_lpf_hz;         // Derivative smoothing LPF cutoff Hz (10..150, prevents D chatter)
    uint16_t pwm_min;          // Stiction breakaway PWM (0..300 out of 1000)
    uint16_t pwm_max;          // Hard PWM ceiling (50..1000 out of 1000)
    uint16_t deadzone;         // Position error deadzone in 12-bit pot counts (0..40)
    uint16_t hard_min_pot;     // Recorded pot count at physical MIN limit switch
    uint16_t hard_max_pot;     // Recorded pot count at physical MAX limit switch
    uint16_t soft_min_pot;     // Clamped operating minimum pot count (inside hard_min + margin)
    uint16_t soft_max_pot;     // Clamped operating maximum pot count (inside hard_max - margin)
    uint16_t center_pot;       // Calibrated center pot count
    uint8_t  invert_dir;       // 0 = normal (+PWM increases pot), 1 = inverted motor direction
    uint8_t  invert_pot;       // 0 = normal, 1 = software invert pot (4092 - raw)
    uint8_t  calibrated;       // 1 if auto-calibration completed cleanly
    uint8_t  reserved;
} sm_motor_cfg_t;

// Per-motor telemetry slice (20 bytes, packed LE)
typedef struct __attribute__((packed)) {
    uint16_t pot_raw;          // Raw 12-bit pot from Arduino (0..4092)
    uint16_t pot_filt;         // Filtered pot after LPF (0..4092)
    uint16_t target;           // Active target (0..4092)
    int16_t  pwm_cmd;          // Applied signed PWM (-1000..+1000)
    uint16_t noise_rms_x100;   // Rolling stationary pot noise RMS * 100
    uint16_t noise_p2p;        // Rolling pot peak-to-peak counts
    uint16_t motor_faults;     // Per-motor SM_FAULT_* bitmask
    uint8_t  mode;             // SM_MODE_*
    uint8_t  limit_bits;       // bit0=MIN triggered, bit1=MAX triggered, bit2=pot_valid
    uint32_t reserved;
} sm_motor_telem_t;

// Full Telemetry Frame Payload (84 bytes, packed LE)
typedef struct __attribute__((packed)) {
    uint32_t         uptime_ms;
    uint16_t         global_faults;     // Global SM_FAULT_* bitmask
    uint16_t         pot_rx_hz;         // Measured Arduino UART packet rate (Hz)
    uint16_t         pot_crc_err;       // Cumulative Arduino UART CRC errors
    uint16_t         pot_age_ms;        // Age of latest valid Arduino packet (ms)
    uint16_t         loop_us;           // Core 1 control loop execution time (us)
    uint8_t          dof_mode;          // 2 or 3
    uint8_t          estop_hw_active;   // 1 if hardware E-Stop is active
    uint32_t         seq;               // Telemetry sequence number
    sm_motor_telem_t motors[SAFEMOTION_NUM_MOTORS];
} sm_telemetry_t;

// Shared CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
static inline uint16_t sm_crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= ((uint16_t)data[i] << 8);
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

#include "control_loop.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "pot_uart.h"
#include "limit_switches.h"
#include "mcpwm_drive.h"
#include "nvs_store.h"

static const char *TAG = "ctrl_loop";
static const float PI_F = 3.14159265358979323846f;

#define HOST_TIMEOUT_US      1500000LL // 1.5 s host heartbeat watchdog while motors enabled
#define OPEN_LOOP_MAX_PWM    250       // Hard safety cap: open-loop calibration never exceeds 25% PWM!
#define BACKOFF_MAX_PWM      160       // Hard safety cap: limit backoff never exceeds 16% PWM!

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
    bool  active;
    bool  primed;
    float last_hz;
} biquad_lpf_t;

typedef struct {
    // Feedback 2nd-order Butterworth LPF
    biquad_lpf_t fb_lpf;

    // Derivative filter state (HPF + smoothing LPF on velocity)
    float prev_pos;
    float d_smooth;
    float d_hpf_out;
    float d_hpf_prev_in;
    bool  d_primed;

    // Runtime targets & modes
    uint8_t  mode;
    uint16_t target;
    int16_t  applied_pwm;
    uint16_t fault_bits;

    // Open-loop / backoff timer
    int16_t  ol_pwm;
    int64_t  ol_deadline_us;
    int8_t   backoff_dir; // +1 away from MIN, -1 away from MAX

    // Wrong-way / runaway & stall safety monitors
    float    ww_ref_pos;
    int32_t  ww_ticks;
    int8_t   ww_dir;

    float    stall_ref_pos;
    int32_t  stall_ticks;

    // Latest telemetry values
    uint16_t pot_raw;
    uint16_t pot_filt;
} motor_rt_t;

static portMUX_TYPE   s_lock = portMUX_INITIALIZER_UNLOCKED;
static sm_motor_cfg_t s_cfg[SAFEMOTION_NUM_MOTORS];
static motor_rt_t     s_rt[SAFEMOTION_NUM_MOTORS];
static uint8_t        s_dof_mode = CONFIG_SAFEMOTION_DEFAULT_DOF;
static uint16_t       s_global_faults = 0;
static int64_t        s_last_host_rx_us = 0;
static bool           s_nvs_save_pending = false;
static uint32_t       s_telem_seq = 0;
static uint16_t       s_loop_us = 0;
static pot_uart_snapshot_t s_last_pot;
static limit_state_t       s_last_lim;

static void biquad_config(biquad_lpf_t *f, float fc_hz, float fs_hz) {
    if (fc_hz <= 0.5f || fc_hz >= fs_hz * 0.45f) {
        f->active = false;
        f->last_hz = fc_hz;
        return;
    }
    if (f->active && fabsf(f->last_hz - fc_hz) < 0.05f) return;

    float w0 = 2.0f * PI_F * fc_hz / fs_hz;
    float c = cosf(w0);
    float s = sinf(w0);
    float alpha = s / 1.41421356237f; // Q = 1/sqrt(2) Butterworth
    float a0 = 1.0f + alpha;

    f->b0 = ((1.0f - c) * 0.5f) / a0;
    f->b1 = (1.0f - c) / a0;
    f->b2 = ((1.0f - c) * 0.5f) / a0;
    f->a1 = (-2.0f * c) / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->active = true;
    f->last_hz = fc_hz;
}

static float biquad_step(biquad_lpf_t *f, float x) {
    if (!f->active) return x;
    if (!f->primed) {
        f->z1 = x * (1.0f - f->b0);
        f->z2 = x * (f->b2 - f->a2);
        f->primed = true;
        return x;
    }
    float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;
    return y;
}

static void init_default_cfg(sm_motor_cfg_t *c) {
    memset(c, 0, sizeof(*c));
    c->kp           = 0.8f;      // Gentle starting P gain
    c->kd           = 0.015f;    // Gentle starting D gain
    c->lpf_hz       = 45.0f;     // Clean 2nd-order Butterworth LPF
    c->hpf_hz       = 2.0f;      // Derivative HPF
    c->d_lpf_hz     = 35.0f;     // Derivative smoothing LPF
    c->pwm_min      = 45;        // 4.5% stiction floor
    c->pwm_max      = 350;       // Conservative 35% ceiling until calibrated
    c->deadzone     = 6;         // 6 counts (~0.15% travel)
    c->hard_min_pot = 200;
    c->hard_max_pot = 3892;
    c->soft_min_pot = 400;
    c->soft_max_pot = 3692;
    c->center_pot   = SAFEMOTION_POT_MID;
    c->invert_dir   = 0;
    c->invert_pot   = 0;
    c->calibrated   = 0;
}

static void disable_all_locked(uint16_t fault_bit) {
    if (fault_bit) s_global_faults |= fault_bit;
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        s_rt[m].mode = SM_MODE_DISABLED;
        s_rt[m].applied_pwm = 0;
        s_rt[m].ol_pwm = 0;
        s_rt[m].ww_ticks = 0;
        s_rt[m].stall_ticks = 0;
    }
    mcpwm_drive_kill_all();
}

void control_loop_init(void) {
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        init_default_cfg(&s_cfg[m]);
        memset(&s_rt[m], 0, sizeof(s_rt[m]));
        s_rt[m].target = SAFEMOTION_POT_MID;
    }

    nvs_store_load(s_cfg, &s_dof_mode);
    s_last_host_rx_us = esp_timer_get_time();

    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        biquad_config(&s_rt[m].fb_lpf, s_cfg[m].lpf_hz, (float)CONFIG_SAFEMOTION_LOOP_HZ);
        s_rt[m].target = s_cfg[m].center_pot;
    }
    ESP_LOGI(TAG, "Safety-first control loop ready (%d Hz, dof=%u)", CONFIG_SAFEMOTION_LOOP_HZ, s_dof_mode);
}

void control_loop_tick(void) {
    int64_t t_start = esp_timer_get_time();
    const float fs = (float)CONFIG_SAFEMOTION_LOOP_HZ;
    const float dt = 1.0f / fs;

    // 1. Poll wired Arduino pot stream & hardware limit switches
    pot_uart_poll();
    pot_uart_snapshot_t pot;
    pot_uart_get_snapshot(&pot);

    limit_state_t lim;
    limit_switches_sample(&lim);

    portENTER_CRITICAL(&s_lock);
    s_last_pot = pot;
    s_last_lim = lim;

    // 2. Global hardware safety checks
    if (lim.estop_hw || mcpwm_drive_hw_estop_latched()) {
        disable_all_locked(SM_FAULT_ESTOP_HW);
    }

    if (!pot.link_alive) {
        disable_all_locked(SM_FAULT_POT_TIMEOUT);
    }

    bool any_active = false;
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        if (s_rt[m].mode != SM_MODE_DISABLED) any_active = true;
    }
    if (any_active && (t_start - s_last_host_rx_us) > HOST_TIMEOUT_US) {
        disable_all_locked(SM_FAULT_HOST_TIMEOUT);
    }

    // 3. Per-motor filtering, safety interlocks, and PD / crawl computation
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        sm_motor_cfg_t *c = &s_cfg[m];
        motor_rt_t *r = &s_rt[m];

        uint16_t raw = pot.pot[m];
        if (c->invert_pot) raw = (uint16_t)(SAFEMOTION_POT_MAX - raw);
        r->pot_raw = raw;

        biquad_config(&r->fb_lpf, c->lpf_hz, fs);
        float filt = biquad_step(&r->fb_lpf, (float)raw);
        if (filt < 0.0f) filt = 0.0f;
        if (filt > (float)SAFEMOTION_POT_MAX) filt = (float)SAFEMOTION_POT_MAX;
        r->pot_filt = (uint16_t)(filt + 0.5f);

        // Dual limit switch wiring fault (both pressed simultaneously = impossible!)
        if (m < s_dof_mode && lim.both_fault[m]) {
            r->fault_bits |= SM_FAULT_LIMIT_BOTH;
            disable_all_locked(SM_FAULT_LIMIT_BOTH);
        }

        // Pot rail fault while enabled (broken pot wiper wire!)
        if (r->mode != SM_MODE_DISABLED && !pot.pot_valid[m]) {
            r->fault_bits |= SM_FAULT_POT_RAIL;
            disable_all_locked(SM_FAULT_POT_RAIL);
        }

        // Compute logical PWM (-1000..+1000 where + increases pot)
        int16_t logical_pwm = 0;
        bool enable_hw = false;

        if (r->mode == SM_MODE_CLOSED_LOOP && s_global_faults == 0 && r->fault_bits == 0) {
            // In closed-loop mode, touching either limit switch immediately halts & latches fault!
            if (lim.min_triggered[m]) {
                r->fault_bits |= SM_FAULT_LIMIT_MIN;
                r->mode = SM_MODE_DISABLED;
            } else if (lim.max_triggered[m]) {
                r->fault_bits |= SM_FAULT_LIMIT_MAX;
                r->mode = SM_MODE_DISABLED;
            } else {
                // Clamp target strictly inside calibrated soft bounds
                uint16_t tgt = r->target;
                if (tgt < c->soft_min_pot) tgt = c->soft_min_pot;
                if (tgt > c->soft_max_pot) tgt = c->soft_max_pot;

                float err = (float)tgt - filt;

                // Derivative on measurement (avoids derivative kick on target step!)
                float vel = 0.0f;
                if (r->d_primed) {
                    float raw_vel = (filt - r->prev_pos) * fs; // counts/sec
                    // Smooth derivative with 1st-order LPF (d_lpf_hz) to kill noise amplification
                    float dlpf = (c->d_lpf_hz > 1.0f) ? c->d_lpf_hz : 35.0f;
                    float alpha_lpf = (dt * 2.0f * PI_F * dlpf) / (1.0f + dt * 2.0f * PI_F * dlpf);
                    r->d_smooth += alpha_lpf * (raw_vel - r->d_smooth);

                    // Optional derivative HPF (hpf_hz): removes slow-drift lag from D term
                    if (c->hpf_hz > 0.2f) {
                        float rc = 1.0f / (2.0f * PI_F * c->hpf_hz);
                        float alpha_hp = rc / (rc + dt);
                        r->d_hpf_out = alpha_hp * (r->d_hpf_out + r->d_smooth - r->d_hpf_prev_in);
                        r->d_hpf_prev_in = r->d_smooth;
                        vel = r->d_hpf_out;
                    } else {
                        vel = r->d_smooth;
                    }
                } else {
                    r->d_primed = true;
                    r->d_smooth = 0.0f;
                    r->d_hpf_out = 0.0f;
                    r->d_hpf_prev_in = 0.0f;
                }
                r->prev_pos = filt;

                if (fabsf(err) <= (float)c->deadzone) {
                    logical_pwm = 0;
                    r->ww_ticks = 0;
                    r->stall_ticks = 0;
                } else {
                    float u = c->kp * err - c->kd * vel;
                    // Apply stiction breakaway floor when commanding motion
                    if (u > 1.0f) {
                        u += (float)c->pwm_min;
                    } else if (u < -1.0f) {
                        u -= (float)c->pwm_min;
                    }
                    float ceiling = (float)(c->pwm_max > SAFEMOTION_PWM_SCALE ? SAFEMOTION_PWM_SCALE : c->pwm_max);
                    if (u > ceiling) u = ceiling;
                    if (u < -ceiling) u = -ceiling;
                    logical_pwm = (int16_t)lroundf(u);

                    // ---- WRONG-WAY / RUNAWAY HARDWARE GUARD ----
                    // Only trigger when actively driving TOWARD target (pwm_dir == err_dir),
                    // never during normal D-term inertial braking!
                    int8_t err_dir = (err > 60.0f) ? 1 : (err < -60.0f) ? -1 : 0;
                    int8_t pwm_dir = (logical_pwm > (int16_t)(c->pwm_min + 35)) ? 1 :
                                     (logical_pwm < -(int16_t)(c->pwm_min + 35)) ? -1 : 0;
                    if (err_dir != 0 && pwm_dir == err_dir) {
                        if (err_dir != r->ww_dir) {
                            r->ww_dir = err_dir;
                            r->ww_ref_pos = filt;
                            r->ww_ticks = 0;
                        } else {
                            r->ww_ticks++;
                            float delta = (filt - r->ww_ref_pos) * (float)err_dir;
                            float vel_along = r->d_smooth * (float)err_dir;
                            // Genuine wrong-way runaway: after 120 ms of driving toward target,
                            // pot has moved >50 counts AWAY and is STILL moving away!
                            if (delta < -50.0f && vel_along < -60.0f && r->ww_ticks >= 120) {
                                r->fault_bits |= SM_FAULT_WRONG_WAY;
                                disable_all_locked(SM_FAULT_WRONG_WAY);
                                logical_pwm = 0;
                            } else if (r->ww_ticks >= 220) {
                                r->ww_ref_pos = filt;
                                r->ww_ticks = 0;
                            }
                        }
                    } else {
                        r->ww_ticks = 0;
                        r->ww_dir = 0;
                    }

                    // ---- STALL / DETACHED POT GUARD ----
                    int16_t abs_pwm = (logical_pwm >= 0) ? logical_pwm : -logical_pwm;
                    if (abs_pwm > (int16_t)(c->pwm_max * 6 / 10) && fabsf(err) > 80.0f) {
                        if (r->stall_ticks == 0) r->stall_ref_pos = filt;
                        r->stall_ticks++;
                        if (fabsf(filt - r->stall_ref_pos) >= 8.0f) {
                            r->stall_ticks = 0;
                            r->stall_ref_pos = filt;
                        } else if (r->stall_ticks >= (int32_t)(fs * 0.55f)) {
                            r->fault_bits |= SM_FAULT_STALL;
                            disable_all_locked(SM_FAULT_STALL);
                            logical_pwm = 0;
                        }
                    } else {
                        r->stall_ticks = 0;
                    }
                }
                enable_hw = (r->mode == SM_MODE_CLOSED_LOOP);
            }
        } else if (r->mode == SM_MODE_OPEN_LOOP && s_global_faults == 0) {
            if (t_start >= r->ol_deadline_us) {
                r->mode = SM_MODE_DISABLED;
                r->ol_pwm = 0;
            } else {
                // Stop immediately if driving into an active limit switch!
                if ((r->ol_pwm < 0 && lim.min_triggered[m]) ||
                    (r->ol_pwm > 0 && lim.max_triggered[m])) {
                    r->mode = SM_MODE_DISABLED;
                    r->ol_pwm = 0;
                    logical_pwm = 0;
                } else {
                    logical_pwm = r->ol_pwm;
                    enable_hw = true;
                }
            }
        } else if (r->mode == SM_MODE_BACKOFF) {
            // Backoff ONLY moves away from the triggered limit switch and stops once clear!
            bool still_on_sw = (r->backoff_dir > 0) ? lim.min_triggered[m] : lim.max_triggered[m];
            bool hit_other   = (r->backoff_dir > 0) ? lim.max_triggered[m] : lim.min_triggered[m];
            if (hit_other || t_start >= r->ol_deadline_us || !still_on_sw) {
                r->mode = SM_MODE_DISABLED;
                r->ol_pwm = 0;
                logical_pwm = 0;
            } else {
                logical_pwm = r->ol_pwm;
                enable_hw = (s_global_faults == 0);
            }
        } else {
            r->d_primed = false;
            r->prev_pos = filt;
            r->ww_ticks = 0;
            r->stall_ticks = 0;
        }

        // Convert logical PWM (+ increases pot) to hardware H-bridge PWM (respecting invert_dir)
        int16_t hw_pwm = c->invert_dir ? (int16_t)(-logical_pwm) : logical_pwm;
        bool block_hw_neg = c->invert_dir ? lim.max_triggered[m] : lim.min_triggered[m];
        bool block_hw_pos = c->invert_dir ? lim.min_triggered[m] : lim.max_triggered[m];

        r->applied_pwm = enable_hw ? logical_pwm : 0;
        mcpwm_drive_set(m, hw_pwm, enable_hw, block_hw_neg, block_hw_pos);
    }

    int64_t elapsed = esp_timer_get_time() - t_start;
    s_loop_us = (elapsed > 65535LL) ? 65535U : (uint16_t)elapsed;
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_estop(void) {
    portENTER_CRITICAL(&s_lock);
    disable_all_locked(SM_FAULT_ESTOP_SW);
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_clear_faults(void) {
    mcpwm_drive_clear_hw_estop();
    portENTER_CRITICAL(&s_lock);
    s_global_faults = 0;
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        s_rt[m].fault_bits = 0;
        s_rt[m].mode = SM_MODE_DISABLED;
        s_rt[m].applied_pwm = 0;
    }
    s_last_host_rx_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_set_targets(const uint16_t targets[SAFEMOTION_NUM_MOTORS]) {
    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        uint16_t t = targets[m];
        if (t > SAFEMOTION_POT_MAX) t = SAFEMOTION_POT_MAX;
        s_rt[m].target = t;
    }
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_enable_mask(uint8_t mask, bool hold_current) {
    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        if ((mask & (1U << m)) && m < s_dof_mode && s_global_faults == 0 && s_rt[m].fault_bits == 0) {
            if (hold_current) {
                uint16_t cur = s_rt[m].pot_filt;
                if (cur < s_cfg[m].soft_min_pot) cur = s_cfg[m].soft_min_pot;
                if (cur > s_cfg[m].soft_max_pot) cur = s_cfg[m].soft_max_pot;
                s_rt[m].target = cur;
            }
            s_rt[m].d_primed = false;
            s_rt[m].ww_ticks = 0;
            s_rt[m].stall_ticks = 0;
            s_rt[m].mode = SM_MODE_CLOSED_LOOP;
        } else {
            s_rt[m].mode = SM_MODE_DISABLED;
            s_rt[m].applied_pwm = 0;
        }
    }
    portEXIT_CRITICAL(&s_lock);
}

bool control_cmd_open_loop(uint8_t motor, int16_t pwm, uint16_t dur_ms) {
    if (motor >= SAFEMOTION_NUM_MOTORS) return false;
    if (pwm > OPEN_LOOP_MAX_PWM)  pwm = OPEN_LOOP_MAX_PWM;
    if (pwm < -OPEN_LOOP_MAX_PWM) pwm = -OPEN_LOOP_MAX_PWM;
    if (dur_ms > 1500) dur_ms = 1500;

    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    if (s_global_faults != 0) {
        portEXIT_CRITICAL(&s_lock);
        return false;
    }
    if (pwm == 0 || dur_ms == 0) {
        s_rt[motor].mode = SM_MODE_DISABLED;
        s_rt[motor].ol_pwm = 0;
    } else {
        s_rt[motor].ol_pwm = pwm;
        s_rt[motor].ol_deadline_us = s_last_host_rx_us + ((int64_t)dur_ms * 1000LL);
        s_rt[motor].mode = SM_MODE_OPEN_LOOP;
    }
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool control_cmd_backoff_limit(uint8_t motor, uint16_t pwm_mag, uint16_t dur_ms) {
    if (motor >= SAFEMOTION_NUM_MOTORS) return false;
    if (pwm_mag > BACKOFF_MAX_PWM) pwm_mag = BACKOFF_MAX_PWM;
    if (dur_ms > 1500) dur_ms = 1500;

    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    bool on_min = s_last_lim.min_triggered[motor];
    bool on_max = s_last_lim.max_triggered[motor];
    if ((on_min && on_max) || (!on_min && !on_max) || s_global_faults != 0) {
        portEXIT_CRITICAL(&s_lock);
        return false;
    }
    // Clear the single limit fault on this motor so we can gently back away
    s_rt[motor].fault_bits &= ~(SM_FAULT_LIMIT_MIN | SM_FAULT_LIMIT_MAX);
    s_rt[motor].backoff_dir = on_min ? 1 : -1;
    s_rt[motor].ol_pwm = (int16_t)(s_rt[motor].backoff_dir * (int16_t)pwm_mag);
    s_rt[motor].ol_deadline_us = s_last_host_rx_us + ((int64_t)dur_ms * 1000LL);
    s_rt[motor].mode = SM_MODE_BACKOFF;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

void control_cmd_set_motor_cfg(uint8_t motor, const sm_motor_cfg_t *cfg) {
    if (motor >= SAFEMOTION_NUM_MOTORS || !cfg) return;
    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    s_cfg[motor] = *cfg;
    if (s_cfg[motor].pwm_max > SAFEMOTION_PWM_SCALE) s_cfg[motor].pwm_max = SAFEMOTION_PWM_SCALE;
    if (s_cfg[motor].pwm_min > 350) s_cfg[motor].pwm_min = 350;
    if (s_cfg[motor].soft_min_pot >= s_cfg[motor].soft_max_pot) {
        s_cfg[motor].soft_min_pot = 200;
        s_cfg[motor].soft_max_pot = 3892;
    }
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_get_motor_cfg(uint8_t motor, sm_motor_cfg_t *out) {
    if (motor >= SAFEMOTION_NUM_MOTORS || !out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_cfg[motor];
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_set_dof(uint8_t dof) {
    if (dof != 2 && dof != 3) return;
    portENTER_CRITICAL(&s_lock);
    s_dof_mode = dof;
    if (dof == 2) {
        s_rt[2].mode = SM_MODE_DISABLED;
        s_rt[2].applied_pwm = 0;
    }
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_ping(void) {
    portENTER_CRITICAL(&s_lock);
    s_last_host_rx_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_lock);
}

void control_cmd_request_nvs_save(void) {
    portENTER_CRITICAL(&s_lock);
    s_nvs_save_pending = true;
    portEXIT_CRITICAL(&s_lock);
}

bool control_consume_nvs_save_request(sm_motor_cfg_t out_cfgs[SAFEMOTION_NUM_MOTORS], uint8_t *out_dof) {
    bool pending = false;
    portENTER_CRITICAL(&s_lock);
    if (s_nvs_save_pending) {
        s_nvs_save_pending = false;
        memcpy(out_cfgs, s_cfg, sizeof(s_cfg));
        *out_dof = s_dof_mode;
        pending = true;
    }
    portEXIT_CRITICAL(&s_lock);
    return pending;
}

void control_get_telemetry(sm_telemetry_t *out) {
    memset(out, 0, sizeof(*out));
    portENTER_CRITICAL(&s_lock);
    out->uptime_ms       = (uint32_t)(esp_timer_get_time() / 1000LL);
    out->global_faults   = s_global_faults;
    out->pot_rx_hz       = s_last_pot.rx_hz;
    out->pot_crc_err     = s_last_pot.crc_errors;
    out->pot_age_ms      = s_last_pot.age_ms;
    out->loop_us         = s_loop_us;
    out->dof_mode        = s_dof_mode;
    out->estop_hw_active = s_last_lim.estop_hw ? 1 : 0;
    out->seq             = ++s_telem_seq;

    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        sm_motor_telem_t *mt = &out->motors[m];
        mt->pot_raw        = s_rt[m].pot_raw;
        mt->pot_filt       = s_rt[m].pot_filt;
        mt->target         = s_rt[m].target;
        mt->pwm_cmd        = s_rt[m].applied_pwm;
        mt->noise_rms_x100 = s_last_pot.noise_rms_x100[m];
        mt->noise_p2p      = s_last_pot.noise_p2p[m];
        mt->motor_faults   = s_rt[m].fault_bits;
        mt->mode           = s_rt[m].mode;
        mt->limit_bits     = (s_last_lim.min_triggered[m] ? 1U : 0U) |
                             (s_last_lim.max_triggered[m] ? 2U : 0U) |
                             (s_last_pot.pot_valid[m]     ? 4U : 0U);
    }
    portEXIT_CRITICAL(&s_lock);
}

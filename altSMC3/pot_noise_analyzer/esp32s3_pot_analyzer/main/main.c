#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "direct_adc.h"
#include "arduino_link.h"
#include "motor_pwm.h"

// =================================================================================================
// CONFIGURATION & CONSTANTS
// =================================================================================================

#define PHASE_DURATION_MS   1000
#define SAMPLE_PERIOD_US    1000    // 1000 Hz deterministic test sampling (~1000 samples/phase)
#define SPIKE_THRESH_12BIT  16.0f   // 16 counts on 12-bit scale == 4 counts on 10-bit scale
#define CMD_BUF_LEN         64

typedef enum {
    PHASE_BEFORE  = 0,
    PHASE_FORWARD = 1,
    PHASE_STOP    = 2,
    PHASE_REVERSE = 3,
    PHASE_AFTER   = 4,
    NUM_PHASES    = 5,
} phase_id_t;

typedef enum {
    MODE_DIRECT  = 1,
    MODE_ARDUINO = 2,
    MODE_BOTH    = 3,
} test_mode_t;

typedef struct {
    uint32_t count;
    float    min_val;
    float    max_val;
    float    prev_val;
    float    max_step;
    uint32_t spikes;
    double   mean;
    double   m2;
} phase_stats_t;

typedef struct {
    bool          valid;
    uint8_t       motor_mask;
    int16_t       test_pwm;
    phase_stats_t direct_trim[NUM_PHASES][ANALYZER_NUM_MOTORS];
    phase_stats_t direct_raw[NUM_PHASES][ANALYZER_NUM_MOTORS];
    uint32_t      adc_overflows;
} direct_run_t;

typedef struct {
    bool          valid;
    uint8_t       motor_mask;
    int16_t       test_pwm;
    phase_stats_t pot[NUM_PHASES][ANALYZER_NUM_MOTORS];
    uint32_t      rx_frames;
    uint32_t      crc_errors;
    uint32_t      seq_drops;
    uint16_t      rx_hz;
    bool          link_seen;
} arduino_run_t;

static direct_run_t  s_last_direct  = { 0 };
static arduino_run_t s_last_arduino = { 0 };
static int16_t       s_test_pwm     = 50; // Matches pot_noise_analyzer.ino default (50/255)

// Stdin command queue + immediate abort flag
static QueueHandle_t s_cmd_queue = NULL;
static volatile bool s_abort_req = false;
static volatile bool s_in_active_op = false;

// =================================================================================================
// STATISTICS HELPERS (Welford's online algorithm)
// =================================================================================================

static void stats_reset(phase_stats_t *s) {
    s->count    = 0;
    s->min_val  = 4095.0f;
    s->max_val  = 0.0f;
    s->prev_val = 0.0f;
    s->max_step = 0.0f;
    s->spikes   = 0;
    s->mean     = 0.0;
    s->m2       = 0.0;
}

static void stats_add(phase_stats_t *s, float x, double ref_mean, bool track_spikes) {
    if (s->count == 0) {
        s->min_val  = x;
        s->max_val  = x;
        s->prev_val = x;
    } else {
        if (x < s->min_val) s->min_val = x;
        if (x > s->max_val) s->max_val = x;
        float step = fabsf(x - s->prev_val);
        if (step > s->max_step) s->max_step = step;
        s->prev_val = x;
    }

    s->count++;
    double dx = (double)x - s->mean;
    s->mean += dx / (double)s->count;
    double dx2 = (double)x - s->mean;
    s->m2 += dx * dx2;

    if (track_spikes && fabs((double)x - ref_mean) >= (double)SPIKE_THRESH_12BIT) {
        s->spikes++;
    }
}

static float stats_p2p(const phase_stats_t *s) {
    return (s->count > 0) ? (s->max_val - s->min_val) : 0.0f;
}

static float stats_stddev(const phase_stats_t *s) {
    if (s->count < 2) return 0.0f;
    return (float)sqrt(s->m2 / (double)(s->count - 1));
}

// Effective noise-free resolution in bits on a 12-bit (0..4095) full scale
static float calc_noise_free_bits(float p2p_12) {
    if (p2p_12 <= 1.0f) return 12.0f;
    float bits = 12.0f - log2f(p2p_12);
    return (bits < 0.0f) ? 0.0f : bits;
}

static const char *phase_name(phase_id_t p, int16_t pwm) {
    static char buf[16];
    switch (p) {
        case PHASE_BEFORE:  return "BEFORE ";
        case PHASE_FORWARD: snprintf(buf, sizeof(buf), "FWD %-3d", pwm); return buf;
        case PHASE_STOP:    return "STOP   ";
        case PHASE_REVERSE: snprintf(buf, sizeof(buf), "REV %-3d", pwm); return buf;
        case PHASE_AFTER:   return "AFTER  ";
        default:            return "???    ";
    }
}

// =================================================================================================
// STDIN READER TASK (Core 0 — works seamlessly on Native USB Serial/JTAG or UART0)
// =================================================================================================

static void stdin_task(void *arg) {
    (void)arg;
    char line[CMD_BUF_LEN];
    int  pos = 0;

    for (;;) {
        int c = getchar();
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Instant abort during test or live stream
        if (s_in_active_op && (c == 's' || c == 'S' || c == 'x' || c == 'X' || c == 'q' || c == 'Q')) {
            s_abort_req = true;
            motor_pwm_stop_all();
            pos = 0;
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (pos > 0) {
                line[pos] = '\0';
                xQueueSend(s_cmd_queue, line, 0);
                pos = 0;
            }
        } else if (c == 0x08 || c == 0x7F) {
            if (pos > 0) pos--;
        } else if (pos < CMD_BUF_LEN - 1 && isprint(c)) {
            line[pos++] = (char)tolower(c);
        }
    }
}

// =================================================================================================
// REPORTING
// =================================================================================================

static void print_driven_header(const char *title, uint8_t motor_mask, int16_t pwm) {
    printf("\n======================================================================================\n");
    printf("%s  (Driven: ", title);
    bool first = true;
    for (int i = 0; i < ANALYZER_NUM_MOTORS; ++i) {
        if (motor_mask & (1U << i)) {
            if (!first) printf(", ");
            printf("M%d", i + 1);
            first = false;
        }
    }
    printf(" @ PWM %d/255, %d kHz MCPWM, WiFi=OFF, BT=OFF)\n", pwm, CONFIG_ANALYZER_PWM_KHZ);
    printf("======================================================================================\n");
}

static void print_verdict(float worst_p2p_12, float worst_std_12, float worst_shift_12) {
    float p2p_10 = worst_p2p_12 / 4.0f;
    float std_10 = worst_std_12 / 4.0f;
    printf("  Verdict: ");
    if (worst_p2p_12 <= 8.0f && worst_std_12 <= 2.0f && fabsf(worst_shift_12) < 8.0f) {
        printf("ULTIMATE CLEAN (<=2 counts @ 10-bit equiv, %.1f noise-free bits!)\n",
               calc_noise_free_bits(worst_p2p_12));
    } else if (p2p_10 <= 4.0f && std_10 <= 1.2f && fabsf(worst_shift_12) < 8.0f) {
        printf("CLEAN (low noise, %.1f noise-free bits)\n", calc_noise_free_bits(worst_p2p_12));
    } else if (p2p_10 <= 12.0f && std_10 <= 3.0f) {
        printf("MODERATE NOISE (add 100nF wiper->GND caps & twisted/shielded pot wire)\n");
    } else {
        printf("HIGH NOISE / EMI (check star ground, 100nF caps, or opto-isolate Arduino UART)\n");
    }
    if (fabsf(worst_shift_12) >= 12.0f) {
        printf("  NOTE   : DC mean shifted %.1f counts during motor drive -> ground bounce / rail droop!\n",
               worst_shift_12);
    }
}

static void print_series_report(const char *label,
                                const phase_stats_t stats[NUM_PHASES][ANALYZER_NUM_MOTORS],
                                int16_t pwm) {
    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        printf("\n--- %s | Motor %d (12-bit 0..4095 scale; /4 = 10-bit Uno equiv) ---\n", label, m + 1);
        printf("Phase   |   N  |   Mean  |  Pk-Pk(12b) | Pk-Pk(10b) | StdDev(12b) | MaxStep | Spikes(>=16)\n");
        printf("--------+------+---------+-------------+------------+-------------+---------+-------------\n");
        for (int p = 0; p < NUM_PHASES; ++p) {
            const phase_stats_t *s = &stats[p][m];
            float p2p = stats_p2p(s);
            float sd  = stats_stddev(s);
            if (p == PHASE_BEFORE) {
                printf("%-7s | %4lu | %7.1f | %11.1f | %10.2f | %11.2f | %7.1f | baseline\n",
                       phase_name((phase_id_t)p, pwm), (unsigned long)s->count,
                       s->mean, p2p, p2p / 4.0f, sd, s->max_step);
            } else {
                printf("%-7s | %4lu | %7.1f | %11.1f | %10.2f | %11.2f | %7.1f | %lu\n",
                       phase_name((phase_id_t)p, pwm), (unsigned long)s->count,
                       s->mean, p2p, p2p / 4.0f, sd, s->max_step, (unsigned long)s->spikes);
            }
        }

        const phase_stats_t *bef = &stats[PHASE_BEFORE][m];
        const phase_stats_t *fwd = &stats[PHASE_FORWARD][m];
        const phase_stats_t *rev = &stats[PHASE_REVERSE][m];
        const phase_stats_t *aft = &stats[PHASE_AFTER][m];

        float bef_p2p = stats_p2p(bef);
        float bef_std = stats_stddev(bef);
        float mot_p2p = fmaxf(stats_p2p(fwd), stats_p2p(rev));
        float mot_std = fmaxf(stats_stddev(fwd), stats_stddev(rev));
        float f_shift = (float)(fwd->mean - bef->mean);
        float r_shift = (float)(rev->mean - bef->mean);
        float mot_shift = (fabsf(f_shift) > fabsf(r_shift)) ? f_shift : r_shift;
        float aft_p2p = stats_p2p(aft);

        printf("  Summary: Before Pk-Pk=%.1f (Std=%.2f) | Motion Pk-Pk=%.1f (Std=%.2f, Shift=%+.1f) | After Pk-Pk=%.1f\n",
               bef_p2p, bef_std, mot_p2p, mot_std, mot_shift, aft_p2p);
        print_verdict(mot_p2p, mot_std, mot_shift);
    }
}

static void print_ab_comparison(void) {
    if (!s_last_direct.valid || !s_last_arduino.valid) {
        printf("\n[Compare] Need both a Direct run and an Arduino run first.\n");
        printf("  Direct run cached : %s\n", s_last_direct.valid  ? "YES" : "NO  (run 'analyze direct')");
        printf("  Arduino run cached: %s\n", s_last_arduino.valid ? "YES" : "NO  (run 'analyze arduino')");
        return;
    }

    printf("\n==========================================================================================\n");
    printf("HEAD-TO-HEAD A/B COMPARISON: DIRECT ESP32-S3 ADC1 vs ARDUINO 5V RATIOMETRIC BRIDGE\n");
    printf("  (All values on 12-bit 0..4095 scale | Lower Pk-Pk & StdDev = Cleaner | Higher Bits = Better)\n");
    printf("==========================================================================================\n");
    printf("Motor | Source          | Base Pk-Pk | Motion Pk-Pk | Motion Std | DC Shift | Clean Bits\n");
    printf("------+-----------------+------------+--------------+------------+----------+-----------\n");

    float total_direct_std = 0.0f;
    float total_arduino_std = 0.0f;

    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        // 1. Direct Raw (single sample)
        float dr_base = stats_p2p(&s_last_direct.direct_raw[PHASE_BEFORE][m]);
        float dr_mot  = fmaxf(stats_p2p(&s_last_direct.direct_raw[PHASE_FORWARD][m]),
                              stats_p2p(&s_last_direct.direct_raw[PHASE_REVERSE][m]));
        float dr_std  = fmaxf(stats_stddev(&s_last_direct.direct_raw[PHASE_FORWARD][m]),
                              stats_stddev(&s_last_direct.direct_raw[PHASE_REVERSE][m]));
        float dr_shf  = (float)(s_last_direct.direct_raw[PHASE_FORWARD][m].mean -
                                s_last_direct.direct_raw[PHASE_BEFORE][m].mean);

        // 2. Direct 24x Trimmed Oversampled
        float dt_base = stats_p2p(&s_last_direct.direct_trim[PHASE_BEFORE][m]);
        float dt_mot  = fmaxf(stats_p2p(&s_last_direct.direct_trim[PHASE_FORWARD][m]),
                              stats_p2p(&s_last_direct.direct_trim[PHASE_REVERSE][m]));
        float dt_std  = fmaxf(stats_stddev(&s_last_direct.direct_trim[PHASE_FORWARD][m]),
                              stats_stddev(&s_last_direct.direct_trim[PHASE_REVERSE][m]));
        float dt_shf  = (float)(s_last_direct.direct_trim[PHASE_FORWARD][m].mean -
                                s_last_direct.direct_trim[PHASE_BEFORE][m].mean);

        // 3. Arduino 5V Ratiometric Bridge
        float ar_base = stats_p2p(&s_last_arduino.pot[PHASE_BEFORE][m]);
        float ar_mot  = fmaxf(stats_p2p(&s_last_arduino.pot[PHASE_FORWARD][m]),
                              stats_p2p(&s_last_arduino.pot[PHASE_REVERSE][m]));
        float ar_std  = fmaxf(stats_stddev(&s_last_arduino.pot[PHASE_FORWARD][m]),
                              stats_stddev(&s_last_arduino.pot[PHASE_REVERSE][m]));
        float ar_shf  = (float)(s_last_arduino.pot[PHASE_FORWARD][m].mean -
                                s_last_arduino.pot[PHASE_BEFORE][m].mean);

        total_direct_std  += dt_std;
        total_arduino_std += ar_std;

        printf("  M%d  | Direct RAW (1x) | %10.1f | %12.1f | %10.2f | %+8.1f | %6.2f b\n",
               m + 1, dr_base, dr_mot, dr_std, dr_shf, calc_noise_free_bits(dr_mot));
        printf("  M%d  | Direct 24x Trim | %10.1f | %12.1f | %10.2f | %+8.1f | %6.2f b\n",
               m + 1, dt_base, dt_mot, dt_std, dt_shf, calc_noise_free_bits(dt_mot));
        printf("  M%d  | Arduino Bridge  | %10.1f | %12.1f | %10.2f | %+8.1f | %6.2f b\n",
               m + 1, ar_base, ar_mot, ar_std, ar_shf, calc_noise_free_bits(ar_mot));

        if (m < ANALYZER_NUM_MOTORS - 1) {
            printf("------+-----------------+------------+--------------+------------+----------+-----------\n");
        }
    }

    printf("==========================================================================================\n");
    printf("Arduino UART Link Health: rx=%lu frames (%u Hz), crc_err=%lu, seq_drops=%lu\n",
           (unsigned long)s_last_arduino.rx_frames,
           s_last_arduino.rx_hz,
           (unsigned long)s_last_arduino.crc_errors,
           (unsigned long)s_last_arduino.seq_drops);

    if (total_arduino_std + 0.15f < total_direct_std) {
        float ratio = (total_arduino_std > 0.01f) ? (total_direct_std / total_arduino_std) : 99.0f;
        printf("WINNER: ARDUINO 5V RATIOMETRIC BRIDGE (%.2fx lower RMS noise under motor load!)\n", ratio);
    } else if (total_direct_std + 0.15f < total_arduino_std) {
        float ratio = (total_direct_std > 0.01f) ? (total_arduino_std / total_direct_std) : 99.0f;
        printf("WINNER: DIRECT ESP32-S3 24x GDMA ADC1 (%.2fx lower RMS noise under motor load!)\n", ratio);
    } else {
        printf("RESULT: TIE (both paths achieved virtually identical noise floor!)\n");
    }
    printf("==========================================================================================\n\n");
}

// =================================================================================================
// 5-PHASE TEST EXECUTION
// =================================================================================================

static bool record_phase(phase_id_t phase,
                         test_mode_t mode,
                         uint8_t motor_mask,
                         int16_t signed_pwm,
                         bool use_ref,
                         direct_run_t *d_run,
                         arduino_run_t *a_run) {
    for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
        if (mode & MODE_DIRECT) {
            stats_reset(&d_run->direct_trim[phase][m]);
            stats_reset(&d_run->direct_raw[phase][m]);
        }
        if (mode & MODE_ARDUINO) {
            stats_reset(&a_run->pot[phase][m]);
        }
    }

    motor_pwm_drive(motor_mask, signed_pwm);
    if (mode & MODE_DIRECT) {
        direct_adc_flush();
    }

    int64_t start_us = esp_timer_get_time();
    int64_t next_us  = start_us + SAMPLE_PERIOD_US;
    int64_t end_us   = start_us + (int64_t)PHASE_DURATION_MS * 1000LL;

    while (esp_timer_get_time() < end_us) {
        if (s_abort_req) {
            motor_pwm_stop_all();
            return false;
        }

        // Always keep UART drained so RX FIFO never overflows
        if (mode & MODE_ARDUINO) {
            arduino_link_poll();
        }

        int64_t now = esp_timer_get_time();
        if (now < next_us) {
            // Yield briefly if we have > 1 ms left; otherwise spin for crisp 1 kHz timing
            if (next_us - now > 1200) {
                vTaskDelay(1);
            }
            continue;
        }
        next_us += SAMPLE_PERIOD_US;

        if (mode & MODE_DIRECT) {
            direct_adc_sample_t adc;
            direct_adc_read(&adc);
            if (adc.overflow) d_run->adc_overflows++;
            for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
                double ref_t = use_ref ? d_run->direct_trim[PHASE_BEFORE][m].mean : 0.0;
                double ref_r = use_ref ? d_run->direct_raw[PHASE_BEFORE][m].mean  : 0.0;
                stats_add(&d_run->direct_trim[phase][m], adc.trimmed_12[m],    ref_t, use_ref);
                stats_add(&d_run->direct_raw[phase][m],  adc.raw_single_12[m], ref_r, use_ref);
            }
        }

        if (mode & MODE_ARDUINO) {
            arduino_link_state_t st;
            arduino_link_get_state(&st);
            if (st.link_alive) a_run->link_seen = true;
            for (int m = 0; m < ANALYZER_NUM_MOTORS; ++m) {
                double ref_a = use_ref ? a_run->pot[PHASE_BEFORE][m].mean : 0.0;
                stats_add(&a_run->pot[phase][m], (float)st.pot[m], ref_a, use_ref);
            }
        }
    }

    return true;
}

static void run_analysis(test_mode_t mode, uint8_t motor_mask) {
    direct_run_t  d_tmp = { 0 };
    arduino_run_t a_tmp = { 0 };
    d_tmp.motor_mask = motor_mask;
    d_tmp.test_pwm   = s_test_pwm;
    a_tmp.motor_mask = motor_mask;
    a_tmp.test_pwm   = s_test_pwm;

    if (mode & MODE_ARDUINO) {
        arduino_link_reset_counters();
        // Poll briefly to verify Arduino link before starting motors
        for (int i = 0; i < 15; ++i) {
            arduino_link_poll();
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        arduino_link_state_t st;
        arduino_link_get_state(&st);
        if (!st.link_alive) {
            printf("\n[WARNING] No live Arduino UART frames on GPIO%d @ %d baud!\n",
                   CONFIG_ANALYZER_ARDUINO_RX_GPIO, CONFIG_ANALYZER_ARDUINO_BAUD);
            printf("          Check: Arduino flashed with arduino_ultra_pot_bridge.ino, 1k/2k divider, and GND.\n");
            printf("          Continuing anyway so you can see diagnostics...\n");
        }
    }

    const char *mode_str = (mode == MODE_DIRECT) ? "DIRECT ESP32-S3 ADC1" :
                           (mode == MODE_ARDUINO) ? "ARDUINO 5V UART BRIDGE" :
                                                    "BOTH (DIRECT vs ARDUINO)";

    printf("\n[Analyzer] Starting 5-second test [%s] @ PWM %d/255 (send 's' anytime to abort)...\n",
           mode_str, s_test_pwm);

    s_abort_req    = false;
    s_in_active_op = true;

    bool ok = true;
    printf("  1/5 BEFORE  (1.0s) : Motors OFF (baseline)...\n");
    ok = record_phase(PHASE_BEFORE,  mode, 0,          0,           false, &d_tmp, &a_tmp);
    if (ok) {
        printf("  2/5 FORWARD (1.0s) : Motors FWD @ PWM %d...\n", s_test_pwm);
        ok = record_phase(PHASE_FORWARD, mode, motor_mask, s_test_pwm,  true,  &d_tmp, &a_tmp);
    }
    if (ok) {
        printf("  3/5 STOP    (1.0s) : Motors STOPPED...\n");
        ok = record_phase(PHASE_STOP,    mode, 0,          0,           true,  &d_tmp, &a_tmp);
    }
    if (ok) {
        printf("  4/5 REVERSE (1.0s) : Motors REV @ PWM %d...\n", s_test_pwm);
        ok = record_phase(PHASE_REVERSE, mode, motor_mask, -s_test_pwm, true,  &d_tmp, &a_tmp);
    }
    if (ok) {
        printf("  5/5 AFTER   (1.0s) : Motors OFF (post-move)...\n");
        ok = record_phase(PHASE_AFTER,   mode, 0,          0,           true,  &d_tmp, &a_tmp);
    }

    motor_pwm_stop_all();
    s_in_active_op = false;

    if (!ok) {
        printf("[Analyzer] ABORTED by user. All motors disabled.\n\n");
        return;
    }

    if (mode & MODE_DIRECT) {
        d_tmp.valid   = true;
        s_last_direct = d_tmp;
        print_driven_header("DIRECT ESP32-S3 ADC1 (72 kSPS GDMA 24x TRIMMED + eFuse CAL)", motor_mask, s_test_pwm);
        print_series_report("Direct-24x-Trimmed", s_last_direct.direct_trim, s_test_pwm);
        if (s_last_direct.adc_overflows > 0) {
            printf("\n  [Info] ADC DMA pool overflows: %lu\n", (unsigned long)s_last_direct.adc_overflows);
        }
    }

    if (mode & MODE_ARDUINO) {
        arduino_link_state_t st;
        arduino_link_get_state(&st);
        a_tmp.rx_frames  = st.total_frames;
        a_tmp.crc_errors = st.crc_errors;
        a_tmp.seq_drops  = st.seq_drops;
        a_tmp.rx_hz      = st.rx_hz;
        a_tmp.valid      = true;
        s_last_arduino   = a_tmp;

        print_driven_header("ARDUINO 5V RATIOMETRIC BRIDGE (UART1 500kbps + CRC-16)", motor_mask, s_test_pwm);
        printf("Link Stats: alive=%s | frames=%lu | rate=%u Hz | crc_err=%lu | seq_drops=%lu\n",
               a_tmp.link_seen ? "YES" : "NO",
               (unsigned long)a_tmp.rx_frames, a_tmp.rx_hz,
               (unsigned long)a_tmp.crc_errors, (unsigned long)a_tmp.seq_drops);
        print_series_report("Arduino-UART-Bridge", s_last_arduino.pot, s_test_pwm);
    }

    if (mode == MODE_BOTH) {
        print_ab_comparison();
    } else if (s_last_direct.valid && s_last_arduino.valid) {
        printf("\nTip: Both Direct and Arduino runs are cached! Type 'compare' for the A/B table.\n\n");
    }
}

// =================================================================================================
// LIVE MONITOR (10 Hz wiring & pot travel verifier)
// =================================================================================================

static void run_live_monitor(void) {
    printf("\n[Live] Streaming Direct ADC1 (GPIO4/5/6) + Arduino UART1 (GPIO%d) @ 10 Hz. Send 's' or 'q' to stop.\n",
           CONFIG_ANALYZER_ARDUINO_RX_GPIO);
    s_abort_req    = false;
    s_in_active_op = true;

    int64_t next_print = esp_timer_get_time();
    while (!s_abort_req) {
        arduino_link_poll();
        int64_t now = esp_timer_get_time();
        if (now >= next_print) {
            next_print = now + 100000LL; // 100 ms (10 Hz)
            direct_adc_sample_t adc;
            direct_adc_read(&adc);
            arduino_link_state_t st;
            arduino_link_get_state(&st);

            printf("DIRECT[12b/mV]: M1=%4.0f(%4.0fmV) M2=%4.0f(%4.0fmV) M3=%4.0f(%4.0fmV) | "
                   "ARDUINO[%s %4uHz err=%lu]: M1=%4u M2=%4u M3=%4u\n",
                   adc.trimmed_12[0], adc.mv[0],
                   adc.trimmed_12[1], adc.mv[1],
                   adc.trimmed_12[2], adc.mv[2],
                   st.link_alive ? "OK  " : "WAIT",
                   st.rx_hz, (unsigned long)st.crc_errors,
                   st.pot[0], st.pot[1], st.pot[2]);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    s_in_active_op = false;
    printf("[Live] Stopped.\n\n");
}

// =================================================================================================
// HELP & COMMAND PARSER
// =================================================================================================

static void print_help(void) {
    printf("\n======================================================================================\n");
    printf("ESP32-S3 POT NOISE ANALYZER (No WiFi, No Bluetooth, 240 MHz, 20 kHz MCPWM)\n");
    printf("======================================================================================\n");
    printf("Pinout:\n");
    printf("  Direct ADC1 (3.3V MAX!): M1=CH%d(GPIO4), M2=CH%d(GPIO5), M3=CH%d(GPIO6)\n",
           CONFIG_ANALYZER_M1_ADC_CH, CONFIG_ANALYZER_M2_ADC_CH, CONFIG_ANALYZER_M3_ADC_CH);
    printf("  Arduino UART1 Link     : RX=GPIO%d @ %d baud (1k/2k divider or 6N137 opto-isolator!)\n",
           CONFIG_ANALYZER_ARDUINO_RX_GPIO, CONFIG_ANALYZER_ARDUINO_BAUD);
    printf("  IBT-2 Motors (20 kHz)  : M1=%d/%d/EN%d, M2=%d/%d/EN%d, M3=%d/%d/EN%d\n",
           CONFIG_ANALYZER_M1_RPWM_GPIO, CONFIG_ANALYZER_M1_LPWM_GPIO, CONFIG_ANALYZER_M1_EN_GPIO,
           CONFIG_ANALYZER_M2_RPWM_GPIO, CONFIG_ANALYZER_M2_LPWM_GPIO, CONFIG_ANALYZER_M2_EN_GPIO,
           CONFIG_ANALYZER_M3_RPWM_GPIO, CONFIG_ANALYZER_M3_LPWM_GPIO, CONFIG_ANALYZER_M3_EN_GPIO);
    printf("\nCommands:\n");
    printf("  analyze direct [1|2|3]   Test Direct ESP32-S3 ADC1 (all motors or M1/M2/M3)\n");
    printf("  analyze arduino [1|2|3]  Test Arduino 5V Ratiometric Bridge via UART1\n");
    printf("  analyze both [1|2|3]     Test BOTH simultaneously + print head-to-head winner\n");
    printf("  compare                  Print A/B comparison of last cached Direct vs Arduino runs\n");
    printf("  live                     Stream live 10 Hz values from both Direct & Arduino\n");
    printf("  pwm <0..%d>              Set test PWM (default 50, hard safety cap %d)\n",
           ANALYZER_PWM_HARD_CAP, ANALYZER_PWM_HARD_CAP);
    printf("  stop  (or 's')           Immediately disable all motors / abort active test\n");
    printf("  help                     Show this menu\n");
    printf("======================================================================================\n\n");
}

static uint8_t parse_motor_mask(const char *arg) {
    if (!arg || *arg == '\0') return 0x07; // All 3 motors
    int m = atoi(arg);
    if (m == 1) return 0x01;
    if (m == 2) return 0x02;
    if (m == 3) return 0x04;
    return 0x07;
}

static void handle_command(char *line) {
    char *tok1 = strtok(line, " \t");
    if (!tok1) return;
    char *tok2 = strtok(NULL, " \t");
    char *tok3 = strtok(NULL, " \t");

    if (strcmp(tok1, "stop") == 0 || strcmp(tok1, "s") == 0) {
        motor_pwm_stop_all();
        printf(">>> All motors disabled.\n");
    } else if (strcmp(tok1, "help") == 0 || strcmp(tok1, "?") == 0) {
        print_help();
    } else if (strcmp(tok1, "live") == 0) {
        run_live_monitor();
    } else if (strcmp(tok1, "compare") == 0) {
        print_ab_comparison();
    } else if (strcmp(tok1, "pwm") == 0 && tok2 != NULL) {
        int val = atoi(tok2);
        if (val < 0) val = 0;
        if (val > ANALYZER_PWM_HARD_CAP) val = ANALYZER_PWM_HARD_CAP;
        s_test_pwm = (int16_t)val;
        printf(">>> Test PWM set to %d/255 (hard cap %d).\n", s_test_pwm, ANALYZER_PWM_HARD_CAP);
    } else if (strcmp(tok1, "analyze") == 0) {
        if (!tok2) {
            run_analysis(MODE_BOTH, 0x07);
        } else if (strcmp(tok2, "direct") == 0 || strcmp(tok2, "d") == 0) {
            run_analysis(MODE_DIRECT, parse_motor_mask(tok3));
        } else if (strcmp(tok2, "arduino") == 0 || strcmp(tok2, "a") == 0) {
            run_analysis(MODE_ARDUINO, parse_motor_mask(tok3));
        } else if (strcmp(tok2, "both") == 0 || strcmp(tok2, "b") == 0) {
            run_analysis(MODE_BOTH, parse_motor_mask(tok3));
        } else if (isdigit((unsigned char)tok2[0])) {
            run_analysis(MODE_BOTH, parse_motor_mask(tok2));
        } else {
            printf("Unknown analyze target '%s'. Use: analyze direct|arduino|both [1|2|3]\n", tok2);
        }
    } else {
        printf("Unknown command '%s'. Type 'help' for commands.\n", tok1);
    }
}

void app_main(void) {
    // Keep IDF boot/driver logs quiet once ready so CLI tables stay crisp
    esp_log_level_set("*", ESP_LOG_WARN);

    ESP_ERROR_CHECK(motor_pwm_init());
    ESP_ERROR_CHECK(direct_adc_init());
    ESP_ERROR_CHECK(arduino_link_init());

    s_cmd_queue = xQueueCreate(4, CMD_BUF_LEN);
    xTaskCreatePinnedToCore(stdin_task, "stdin_rx", 3072, NULL, 2, NULL, 0);

    // Give USB Serial/JTAG host a moment to attach
    vTaskDelay(pdMS_TO_TICKS(500));
    print_help();
    printf("Ready > ");
    fflush(stdout);

    char cmd[CMD_BUF_LEN];
    for (;;) {
        arduino_link_poll(); // Keep UART RX fresh while idle
        if (xQueueReceive(s_cmd_queue, cmd, pdMS_TO_TICKS(10)) == pdTRUE) {
            printf("\n");
            handle_command(cmd);
            printf("Ready > ");
            fflush(stdout);
        }
    }
}

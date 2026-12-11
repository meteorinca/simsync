#include "limit_switches.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "limit_sw";

static const int s_min_gpio[SAFEMOTION_NUM_MOTORS] = {
    CONFIG_SAFEMOTION_M1_LIM_MIN_GPIO,
    CONFIG_SAFEMOTION_M2_LIM_MIN_GPIO,
    CONFIG_SAFEMOTION_M3_LIM_MIN_GPIO,
};

static const int s_max_gpio[SAFEMOTION_NUM_MOTORS] = {
    CONFIG_SAFEMOTION_M1_LIM_MAX_GPIO,
    CONFIG_SAFEMOTION_M2_LIM_MAX_GPIO,
    CONFIG_SAFEMOTION_M3_LIM_MAX_GPIO,
};

// 3-tick (3 ms at 1 kHz) asymmetric debounce:
//   Triggering is FAST (2 consecutive ticks = 2 ms) for instant mechanical protection.
//   Releasing requires 5 consecutive clear ticks (5 ms) to prevent contact bounce!
static uint8_t s_min_cnt[SAFEMOTION_NUM_MOTORS];
static uint8_t s_max_cnt[SAFEMOTION_NUM_MOTORS];
static bool    s_min_active[SAFEMOTION_NUM_MOTORS];
static bool    s_max_active[SAFEMOTION_NUM_MOTORS];
static bool    s_estop_active = false;

static inline bool read_switch_raw(int pin) {
    if (pin < 0) return false;
    int lvl = gpio_get_level((gpio_num_t)pin);
#if CONFIG_SAFEMOTION_LIMIT_ACTIVE_HIGH
    return (lvl != 0); // NC to GND with pull-up -> HIGH when switch opens or wire breaks!
#else
    return (lvl == 0); // NO to GND with pull-up -> LOW when switch closes
#endif
}

esp_err_t limit_switches_init(void) {
    uint64_t mask = 0;
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        if (s_min_gpio[m] >= 0) mask |= (1ULL << s_min_gpio[m]);
        if (s_max_gpio[m] >= 0) mask |= (1ULL << s_max_gpio[m]);
    }
#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    mask |= (1ULL << CONFIG_SAFEMOTION_ESTOP_GPIO);
#endif

    if (mask != 0) {
        gpio_config_t cfg = {
            .pin_bit_mask = mask,
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&cfg));
    }

    // Read initial state immediately so startup knows if a switch is already pressed or broken
    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        s_min_active[m] = read_switch_raw(s_min_gpio[m]);
        s_max_active[m] = read_switch_raw(s_max_gpio[m]);
        s_min_cnt[m] = s_min_active[m] ? 5 : 0;
        s_max_cnt[m] = s_max_active[m] ? 5 : 0;
    }
#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    s_estop_active = (gpio_get_level((gpio_num_t)CONFIG_SAFEMOTION_ESTOP_GPIO) != 0);
#endif

    ESP_LOGI(TAG, "Dual limit switches initialized (%s fail-safe)",
             CONFIG_SAFEMOTION_LIMIT_ACTIVE_HIGH ? "NC to GND" : "NO to GND");
    return ESP_OK;
}

static bool debounce_step(bool raw, uint8_t *cnt, bool cur) {
    if (raw) {
        if (*cnt < 5) (*cnt)++;
        if (*cnt >= 2) return true;  // Fast 2 ms trigger
    } else {
        if (*cnt > 0) (*cnt)--;
        if (*cnt == 0) return false; // 5 ms clean release
    }
    return cur;
}

void limit_switches_sample(limit_state_t *out) {
#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    // E-Stop is NC to GND -> HIGH means triggered!
    s_estop_active = (gpio_get_level((gpio_num_t)CONFIG_SAFEMOTION_ESTOP_GPIO) != 0);
#else
    s_estop_active = false;
#endif
    out->estop_hw = s_estop_active;

    for (int m = 0; m < SAFEMOTION_NUM_MOTORS; ++m) {
        bool raw_min = read_switch_raw(s_min_gpio[m]);
        bool raw_max = read_switch_raw(s_max_gpio[m]);
        s_min_active[m] = debounce_step(raw_min, &s_min_cnt[m], s_min_active[m]);
        s_max_active[m] = debounce_step(raw_max, &s_max_cnt[m], s_max_active[m]);

        out->min_triggered[m] = s_min_active[m];
        out->max_triggered[m] = s_max_active[m];
        out->both_fault[m]    = (s_min_active[m] && s_max_active[m]);
    }
}

bool limit_switches_is_min(int motor) {
    if (motor < 0 || motor >= SAFEMOTION_NUM_MOTORS) return true;
    return s_min_active[motor];
}

bool limit_switches_is_max(int motor) {
    if (motor < 0 || motor >= SAFEMOTION_NUM_MOTORS) return true;
    return s_max_active[motor];
}

bool limit_switches_is_estop(void) {
    return s_estop_active;
}

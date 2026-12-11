#include "motor_pwm.h"
#include "direct_adc.h"

#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "motor_pwm";

#define MCPWM_TIMER_RES_HZ 40000000UL

typedef struct {
    int rpwm;
    int lpwm;
    int en;
} motor_pins_t;

static const motor_pins_t s_pins[ANALYZER_NUM_MOTORS] = {
    { CONFIG_ANALYZER_M1_RPWM_GPIO, CONFIG_ANALYZER_M1_LPWM_GPIO, CONFIG_ANALYZER_M1_EN_GPIO },
    { CONFIG_ANALYZER_M2_RPWM_GPIO, CONFIG_ANALYZER_M2_LPWM_GPIO, CONFIG_ANALYZER_M2_EN_GPIO },
    { CONFIG_ANALYZER_M3_RPWM_GPIO, CONFIG_ANALYZER_M3_LPWM_GPIO, CONFIG_ANALYZER_M3_EN_GPIO },
};

typedef struct {
    mcpwm_oper_handle_t oper;
    mcpwm_cmpr_handle_t cmpr_r;
    mcpwm_cmpr_handle_t cmpr_l;
    mcpwm_gen_handle_t  gen_r;
    mcpwm_gen_handle_t  gen_l;
} motor_hw_t;

static mcpwm_timer_handle_t s_timer = NULL;
static uint32_t             s_peak  = 1000;
static motor_hw_t           s_hw[ANALYZER_NUM_MOTORS];

static void disable_motor(int idx) {
    motor_hw_t *hw = &s_hw[idx];
    gpio_set_level((gpio_num_t)s_pins[idx].en, 0);
    mcpwm_generator_set_force_level(hw->gen_r, 0, true);
    mcpwm_generator_set_force_level(hw->gen_l, 0, true);
    mcpwm_comparator_set_compare_value(hw->cmpr_r, 0);
    mcpwm_comparator_set_compare_value(hw->cmpr_l, 0);
}

static esp_err_t setup_motor(int idx) {
    motor_hw_t *hw = &s_hw[idx];
    const motor_pins_t *p = &s_pins[idx];

    gpio_config_t en_cfg = {
        .pin_bit_mask = (1ULL << p->en),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    gpio_set_level((gpio_num_t)p->en, 0);

    mcpwm_operator_config_t oper_cfg = { .group_id = 0 };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &hw->oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(hw->oper, s_timer));

    mcpwm_comparator_config_t cmpr_cfg = { .flags = { .update_cmp_on_tez = 1 } };
    ESP_ERROR_CHECK(mcpwm_new_comparator(hw->oper, &cmpr_cfg, &hw->cmpr_r));
    ESP_ERROR_CHECK(mcpwm_new_comparator(hw->oper, &cmpr_cfg, &hw->cmpr_l));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(hw->cmpr_r, 0));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(hw->cmpr_l, 0));

    mcpwm_generator_config_t gr = { .gen_gpio_num = p->rpwm };
    mcpwm_generator_config_t gl = { .gen_gpio_num = p->lpwm };
    ESP_ERROR_CHECK(mcpwm_new_generator(hw->oper, &gr, &hw->gen_r));
    ESP_ERROR_CHECK(mcpwm_new_generator(hw->oper, &gl, &hw->gen_l));

    ESP_ERROR_CHECK(mcpwm_generator_set_actions_on_compare_event(
        hw->gen_r,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, hw->cmpr_r, MCPWM_GEN_ACTION_LOW),
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, hw->cmpr_r, MCPWM_GEN_ACTION_HIGH),
        MCPWM_GEN_COMPARE_EVENT_ACTION_END()));
    ESP_ERROR_CHECK(mcpwm_generator_set_actions_on_compare_event(
        hw->gen_l,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, hw->cmpr_l, MCPWM_GEN_ACTION_LOW),
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, hw->cmpr_l, MCPWM_GEN_ACTION_HIGH),
        MCPWM_GEN_COMPARE_EVENT_ACTION_END()));

    disable_motor(idx);
    return ESP_OK;
}

esp_err_t motor_pwm_init(void) {
    uint32_t khz = CONFIG_ANALYZER_PWM_KHZ;
    if (khz < 5) khz = 5;
    if (khz > 25) khz = 25;
    uint32_t period_ticks = (MCPWM_TIMER_RES_HZ / (khz * 1000UL)) & ~1UL;
    s_peak = period_ticks / 2;

    mcpwm_timer_config_t timer_cfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MCPWM_TIMER_RES_HZ,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks  = period_ticks,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, &s_timer));

    for (int i = 0; i < ANALYZER_NUM_MOTORS; ++i) {
        ESP_ERROR_CHECK(setup_motor(i));
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(s_timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP));
    ESP_LOGI(TAG, "Center-aligned %lu kHz MCPWM ready (hard cap=%d/255)",
             (unsigned long)khz, ANALYZER_PWM_HARD_CAP);
    return ESP_OK;
}

void motor_pwm_stop_all(void) {
    for (int i = 0; i < ANALYZER_NUM_MOTORS; ++i) {
        disable_motor(i);
    }
}

void motor_pwm_drive(uint8_t motor_mask, int16_t signed_pwm_255) {
    if (signed_pwm_255 > ANALYZER_PWM_HARD_CAP)  signed_pwm_255 = ANALYZER_PWM_HARD_CAP;
    if (signed_pwm_255 < -ANALYZER_PWM_HARD_CAP) signed_pwm_255 = -ANALYZER_PWM_HARD_CAP;

    for (int i = 0; i < ANALYZER_NUM_MOTORS; ++i) {
        if ((motor_mask & (1U << i)) == 0 || signed_pwm_255 == 0) {
            disable_motor(i);
            continue;
        }

        // Toggle EN to clear any latched BTS7960 fault
        gpio_set_level((gpio_num_t)s_pins[i].en, 0);
        gpio_set_level((gpio_num_t)s_pins[i].en, 1);

        uint32_t mag = (uint32_t)(signed_pwm_255 > 0 ? signed_pwm_255 : -signed_pwm_255);
        uint32_t ticks = (mag * s_peak) / 255UL;
        if (ticks == 0) ticks = 1;
        if (ticks >= s_peak) ticks = s_peak - 1;

        motor_hw_t *hw = &s_hw[i];
        if (signed_pwm_255 > 0) {
            mcpwm_generator_set_force_level(hw->gen_l, 0, true);
            mcpwm_comparator_set_compare_value(hw->cmpr_l, 0);
            mcpwm_comparator_set_compare_value(hw->cmpr_r, ticks);
            mcpwm_generator_set_force_level(hw->gen_r, -1, true);
        } else {
            mcpwm_generator_set_force_level(hw->gen_r, 0, true);
            mcpwm_comparator_set_compare_value(hw->cmpr_r, 0);
            mcpwm_comparator_set_compare_value(hw->cmpr_l, ticks);
            mcpwm_generator_set_force_level(hw->gen_l, -1, true);
        }
    }
}

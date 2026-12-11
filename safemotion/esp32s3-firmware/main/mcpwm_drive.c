#include "mcpwm_drive.h"

#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "mcpwm_drive";

#define MCPWM_TIMER_RES_HZ 40000000UL

typedef struct {
    int rpwm_gpio;
    int lpwm_gpio;
    int en_gpio;
} motor_pins_t;

static const motor_pins_t s_pins[SAFEMOTION_NUM_MOTORS] = {
    { CONFIG_SAFEMOTION_M1_RPWM_GPIO, CONFIG_SAFEMOTION_M1_LPWM_GPIO, CONFIG_SAFEMOTION_M1_EN_GPIO },
    { CONFIG_SAFEMOTION_M2_RPWM_GPIO, CONFIG_SAFEMOTION_M2_LPWM_GPIO, CONFIG_SAFEMOTION_M2_EN_GPIO },
    { CONFIG_SAFEMOTION_M3_RPWM_GPIO, CONFIG_SAFEMOTION_M3_LPWM_GPIO, CONFIG_SAFEMOTION_M3_EN_GPIO },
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
static motor_hw_t           s_hw[SAFEMOTION_NUM_MOTORS];

#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
static mcpwm_fault_handle_t s_estop_fault = NULL;
#endif
static volatile bool        s_estop_latched = false;

#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
static bool IRAM_ATTR on_estop_brake_cb(mcpwm_oper_handle_t oper,
                                        const mcpwm_brake_event_data_t *edata,
                                        void *user_data) {
    (void)oper; (void)edata; (void)user_data;
    s_estop_latched = true;
    for (int i = 0; i < SAFEMOTION_NUM_MOTORS; ++i) {
        gpio_set_level((gpio_num_t)s_pins[i].en_gpio, 0);
    }
    return false;
}
#endif

static esp_err_t setup_motor(int idx) {
    motor_hw_t *hw = &s_hw[idx];
    const motor_pins_t *p = &s_pins[idx];

    gpio_config_t en_cfg = {
        .pin_bit_mask = (1ULL << p->en_gpio),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    gpio_set_level((gpio_num_t)p->en_gpio, 0);

    mcpwm_operator_config_t oper_cfg = { .group_id = 0 };
    ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &hw->oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(hw->oper, s_timer));

    mcpwm_comparator_config_t cmpr_cfg = { .flags = { .update_cmp_on_tez = 1 } };
    ESP_ERROR_CHECK(mcpwm_new_comparator(hw->oper, &cmpr_cfg, &hw->cmpr_r));
    ESP_ERROR_CHECK(mcpwm_new_comparator(hw->oper, &cmpr_cfg, &hw->cmpr_l));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(hw->cmpr_r, 0));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(hw->cmpr_l, 0));

    mcpwm_generator_config_t gr = { .gen_gpio_num = p->rpwm_gpio };
    mcpwm_generator_config_t gl = { .gen_gpio_num = p->lpwm_gpio };
    ESP_ERROR_CHECK(mcpwm_new_generator(hw->oper, &gr, &hw->gen_r));
    ESP_ERROR_CHECK(mcpwm_new_generator(hw->oper, &gl, &hw->gen_l));

    // Symmetric center-aligned active-HIGH pulses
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

    // Force LOW at startup (0% duty)
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(hw->gen_r, 0, true));
    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(hw->gen_l, 0, true));

#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    if (s_estop_fault != NULL) {
        mcpwm_brake_config_t brake_cfg = {
            .fault      = s_estop_fault,
            .brake_mode = MCPWM_OPER_BRAKE_MODE_OST,
            .flags      = { .cbc_recover_on_tez = 0 },
        };
        ESP_ERROR_CHECK(mcpwm_operator_set_brake_on_fault(hw->oper, &brake_cfg));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_brake_event(
            hw->gen_r,
            MCPWM_GEN_BRAKE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_OPER_BRAKE_MODE_OST, MCPWM_GEN_ACTION_LOW)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_brake_event(
            hw->gen_l,
            MCPWM_GEN_BRAKE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_OPER_BRAKE_MODE_OST, MCPWM_GEN_ACTION_LOW)));
        mcpwm_operator_event_callbacks_t cbs = { .on_brake_ost = on_estop_brake_cb };
        ESP_ERROR_CHECK(mcpwm_operator_register_event_callbacks(hw->oper, &cbs, NULL));
    }
#endif
    return ESP_OK;
}

esp_err_t mcpwm_drive_init(void) {
    uint32_t khz = CONFIG_SAFEMOTION_PWM_KHZ;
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

#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    mcpwm_gpio_fault_config_t fault_cfg = {
        .group_id = 0,
        .gpio_num = CONFIG_SAFEMOTION_ESTOP_GPIO,
        .flags = {
            .active_level = 1, // NC switch to GND -> HIGH triggers hardware fault
            .pull_up      = 1,
        },
    };
    ESP_ERROR_CHECK(mcpwm_new_gpio_fault(&fault_cfg, &s_estop_fault));
#endif

    for (int i = 0; i < SAFEMOTION_NUM_MOTORS; ++i) {
        ESP_ERROR_CHECK(setup_motor(i));
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(s_timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP));
    ESP_LOGI(TAG, "Center-aligned %lu kHz MCPWM ready (peak=%lu steps)", (unsigned long)khz, (unsigned long)s_peak);
    return ESP_OK;
}

void mcpwm_drive_set(int motor, int16_t signed_pwm, bool enable, bool block_neg, bool block_pos) {
    if (motor < 0 || motor >= SAFEMOTION_NUM_MOTORS) return;
    motor_hw_t *hw = &s_hw[motor];
    const motor_pins_t *p = &s_pins[motor];

    if (!enable || s_estop_latched) {
        gpio_set_level((gpio_num_t)p->en_gpio, 0);
        mcpwm_generator_set_force_level(hw->gen_r, 0, true);
        mcpwm_generator_set_force_level(hw->gen_l, 0, true);
        mcpwm_comparator_set_compare_value(hw->cmpr_r, 0);
        mcpwm_comparator_set_compare_value(hw->cmpr_l, 0);
        return;
    }

    // Hardware-layer directional limit switch interlock!
    if (signed_pwm > 0 && block_pos) signed_pwm = 0;
    if (signed_pwm < 0 && block_neg) signed_pwm = 0;

    if (signed_pwm > SAFEMOTION_PWM_SCALE)  signed_pwm = SAFEMOTION_PWM_SCALE;
    if (signed_pwm < -SAFEMOTION_PWM_SCALE) signed_pwm = -SAFEMOTION_PWM_SCALE;

    gpio_set_level((gpio_num_t)p->en_gpio, 1);

    if (signed_pwm == 0) {
        // Active low-side brake (RPWM=0, LPWM=0, EN=1)
        mcpwm_generator_set_force_level(hw->gen_r, 0, true);
        mcpwm_generator_set_force_level(hw->gen_l, 0, true);
        mcpwm_comparator_set_compare_value(hw->cmpr_r, 0);
        mcpwm_comparator_set_compare_value(hw->cmpr_l, 0);
        return;
    }

    uint32_t mag = (uint32_t)(signed_pwm > 0 ? signed_pwm : -signed_pwm);
    uint32_t ticks = (mag * s_peak) / SAFEMOTION_PWM_SCALE;
    if (ticks >= s_peak) ticks = s_peak - 1;

    if (signed_pwm > 0) {
        mcpwm_generator_set_force_level(hw->gen_l, 0, true);
        mcpwm_comparator_set_compare_value(hw->cmpr_l, 0);
        mcpwm_comparator_set_compare_value(hw->cmpr_r, ticks);
        mcpwm_generator_set_force_level(hw->gen_r, -1, true); // Release force
    } else {
        mcpwm_generator_set_force_level(hw->gen_r, 0, true);
        mcpwm_comparator_set_compare_value(hw->cmpr_r, 0);
        mcpwm_comparator_set_compare_value(hw->cmpr_l, ticks);
        mcpwm_generator_set_force_level(hw->gen_l, -1, true); // Release force
    }
}

void mcpwm_drive_kill_all(void) {
    for (int i = 0; i < SAFEMOTION_NUM_MOTORS; ++i) {
        mcpwm_drive_set(i, 0, false, true, true);
    }
}

bool mcpwm_drive_hw_estop_latched(void) {
    return s_estop_latched;
}

void mcpwm_drive_clear_hw_estop(void) {
    s_estop_latched = false;
#if CONFIG_SAFEMOTION_ESTOP_GPIO >= 0
    for (int i = 0; i < SAFEMOTION_NUM_MOTORS; ++i) {
        mcpwm_operator_recover_from_fault(s_hw[i].oper, s_estop_fault);
    }
#endif
}

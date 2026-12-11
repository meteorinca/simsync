idf_component_register(
    SRCS
        "main.c"
        "direct_adc.c"
        "arduino_link.c"
        "motor_pwm.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_adc
        esp_timer
)

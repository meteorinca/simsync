idf_component_register(
    SRCS
        "main.c"
        "pot_uart.c"
        "limit_switches.c"
        "mcpwm_drive.c"
        "control_loop.c"
        "usb_protocol.c"
        "nvs_store.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer nvs_flash
)

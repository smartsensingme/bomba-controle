idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        embedded_pidr
        esp_engine_driver
        esp_adc
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_mcpwm
        esp_driver_usb_serial_jtag
        esp_hw_support
        esp_timer
        freertos
        log
)

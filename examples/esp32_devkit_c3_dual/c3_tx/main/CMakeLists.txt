idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        ds_proto
        esp_driver_gpio
        esp_driver_usb_serial_jtag
        esp_timer
        freertos
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

idf_component_register(
    SRCS "main.c" "bench_pattern.c" "ds_tests.c"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS
        "../components/ds_proto/src"
        "../components/ds_proto/src/hal"
    PRIV_REQUIRES
        ds_proto
        esp_driver_gpio
        esp_driver_usb_serial_jtag
        esp_timer
        esp_rom
        freertos
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

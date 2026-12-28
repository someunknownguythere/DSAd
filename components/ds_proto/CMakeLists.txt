set(DS_PROTO_SRCS
    "src/ds_config.c"
    "src/ds_crc.c"
    "src/ds_frame.c"
    "src/ds_adapt.c"
    "src/ds_phy.c"
    "src/ds_tx.c"
    "src/ds_rx.c"
    "src/ds_diag.c"
    "src/ds_proto.c"
)

if(DS_PROTO_USE_MOCK)
    list(APPEND DS_PROTO_SRCS "src/hal/ds_hal_mock.c")
else()
    list(APPEND DS_PROTO_SRCS "src/hal/ds_hal_esp_idf.c")
endif()

if(IDF_VERSION_MAJOR GREATER_EQUAL 5)
    set(DS_PROTO_PRIV_REQS
        esp_driver_gpio
        esp_timer
        esp_rom
        esp_hw_support
        freertos
        hal
        soc
    )
else()
    set(DS_PROTO_PRIV_REQS driver esp_timer)
endif()

idf_component_register(
    SRCS ${DS_PROTO_SRCS}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src" "src/hal"
    PRIV_REQUIRES ${DS_PROTO_PRIV_REQS}
)

if(DS_PROTO_USE_MOCK)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC DS_PROTO_USE_MOCK)
endif()

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

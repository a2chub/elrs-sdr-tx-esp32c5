idf_component_register(
    SRCS
        "app_main.c"
        "hal/c5_sdr.c"
        "core/flrc_codec.c"
        "core/flrc_modem.c"
        "core/elrs4_ota.c"
        "core/txbridge_core.c"
    INCLUDE_DIRS
        "."
        "core"
        "hal"
    REQUIRES
        esp_driver_usb_serial_jtag
        esp_hw_support
        esp_phy
        esp_wifi
        esp_timer
        nvs_flash
        soc
)

target_linker_script(${COMPONENT_LIB} INTERFACE "sram_guard.ld")
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra)

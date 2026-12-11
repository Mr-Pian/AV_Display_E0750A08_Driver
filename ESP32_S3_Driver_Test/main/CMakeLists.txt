# Choose one app_main. id_probe.c is the vendor register-LUT comparison.
set(probe_entry "moulin_jd79686.c")
idf_component_register(
    SRCS "${probe_entry}" "probe_bus.c"
    EMBED_FILES "printed_notice.bin"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_rom esp_timer
)

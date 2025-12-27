idf_component_register(
    SRCS "app_main.c" "zb_switch8.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash esp_timer driver
    REQUIRES espressif__esp-zigbee-lib espressif__esp-zboss-lib
)

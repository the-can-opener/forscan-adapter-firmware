idf_component_register(
    SRCS "vbat_adc.c" "can_driver.c" "transport.c" "wifi_ap.c" "stn_state.c" "stn_filter.c"
         "isotp_engine.c" "stn_commands.c" "status_led.c" "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_twai esp_driver_usb_serial_jtag esp_driver_gpio
             esp_driver_rmt esp_adc esp_wifi esp_netif esp_event nvs_flash
             esp_timer lwip
)

idf_component_register(SRCS "main.c" "link.c" "wifi_ap.c" "web.c" "files.c" "web_assets.c" "history.c" "history_sample.c"
                       PRIV_INCLUDE_DIRS "../../shared/charger-monitor"
                       REQUIRES esp_driver_uart esp_driver_usb_serial_jtag esp_wifi esp_netif esp_event
                                nvs_flash esp_http_server esp_timer mbedtls esp_psram esp_hw_support)

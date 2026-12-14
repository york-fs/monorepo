/*
 * Charger monitor ESP32-S3: Wi-Fi hotspot and web app for the STM32's live
 * data. The STM32 owns CAN, the LCD and the SD card; an ESP32 reset or a
 * disconnected browser never affects them.
 */
#include "files.h"
#include "history.h"
#include "link.h"
#include "nvs_flash.h"
#include "web.h"
#include "wifi_ap.h"

void app_main(void)
{
    esp_err_t err = nvs_flash_init(); /* Wi-Fi driver needs NVS */
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    wifi_ap_start(); /* brings up the network stack: must come before the web server */
    files_start();
    history_start();
    web_start();
    link_start();
}

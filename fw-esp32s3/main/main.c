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
    /* The Wi-Fi driver needs NVS. Nothing of ours is in it, so a damaged
     * partition is erased rather than left to stop every boot. */
    if (nvs_flash_init() != ESP_OK) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    wifi_ap_start(); /* brings up the network stack: must come before the web server */
    files_start();
    history_start();
    web_start();
    link_start();
}

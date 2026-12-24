/*
 * Charger monitor ESP32-S3: Wi-Fi hotspot and web app for the STM32's live
 * data. The STM32 owns CAN, the LCD and the SD card; an ESP32 reset or a
 * disconnected browser never affects them.
 */
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "files.h"
#include "history.h"
#include "link.h"
#include "nvs_flash.h"
#include "web.h"

/* Hotspot for the cart (Finn, 17/11/2026). The web app is at http://192.168.4.1/.
 * No captive portal: phones open it in a pop-up, not the browser. */
static void wifi_ap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));

    wifi_config_t cfg = {
        .ap = {
            .ssid = "yfscharger",
            .password = "formulastudent",
            .channel = 1,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());
}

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

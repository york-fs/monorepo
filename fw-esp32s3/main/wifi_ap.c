/* Wi-Fi hotspot for the cart: SSID "yfscharger", WPA2 password "formulastudent"
 * (Finn, 17/11/2026). The web app is at http://192.168.4.1/. No captive
 * portal (Finn, 17/11/2026: phones open it in a pop-up, not the browser). */
#include "wifi_ap.h"

#include <string.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"

#define AP_SSID     "yfscharger"
#define AP_PASSWORD "formulastudent"
#define AP_CHANNEL  6
#define AP_MAX_STA  4

void wifi_ap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));

    wifi_config_t cfg = { 0 };
    strcpy((char *)cfg.ap.ssid, AP_SSID);
    cfg.ap.ssid_len = strlen(AP_SSID);
    strcpy((char *)cfg.ap.password, AP_PASSWORD);
    cfg.ap.channel = AP_CHANNEL;
    cfg.ap.max_connection = AP_MAX_STA;
    cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

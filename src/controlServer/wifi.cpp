#include "wifi.hpp"

#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

bool WiFiManager::wifi_init_ap()
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t* ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == nullptr) {
        ESP_LOGE(tag, "Failed to create AP network interface");
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {};
    const size_t ssid_len = std::strlen(ssid);
    const size_t password_len = std::strlen(password);
    if (ssid_len == 0 || ssid_len > sizeof(wifi_config.ap.ssid) ||
        password_len < 8 || password_len >= sizeof(wifi_config.ap.password)) {
        ESP_LOGE(tag, "AP SSID or password length is invalid");
        return false;
    }
    std::memcpy(wifi_config.ap.ssid, ssid, ssid_len);
    std::memcpy(wifi_config.ap.password, password, password_len);
    wifi_config.ap.ssid_len = ssid_len;
    wifi_config.ap.channel = 1;
    wifi_config.ap.max_connection = 4;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    esp_netif_ip_info_t ip_info;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(ap_netif, &ip_info));
    ESP_LOGI(tag, "AP %s ready; open http://" IPSTR, ssid, IP2STR(&ip_info.ip));
    return true;
}


bool WiFiManager::wifi_init()
{
    if (CONFIG_LOG_MAXIMUM_LEVEL > CONFIG_LOG_DEFAULT_LEVEL) {
        /* If you only want to open more logs in the wifi module, you need to make the max level greater than the default level,
         * and call esp_log_level_set() before esp_wifi_init() to improve the log level of the wifi module. */
        esp_log_level_set("wifi", static_cast<esp_log_level_t>(CONFIG_LOG_MAXIMUM_LEVEL));
    }

    ESP_LOGI(wifi::TAG, "ESP_WIFI_MODE_AP");
    return wifi_init_ap();
}

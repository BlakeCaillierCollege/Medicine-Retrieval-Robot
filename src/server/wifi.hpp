#pragma once
#include "secrets.hpp"
#include <cstring>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"

namespace wifi {
inline constexpr const char* ssid = AP_SSID;
inline constexpr const char* password = AP_PASSWORD;
inline constexpr const char* TAG = "wifi";
};

class WiFiManager {
    private:
        bool startAccessPoint();
    public:
        const char* ssid;
        const char* password;
        const char* tag;
        WiFiManager(const char* ssid, const char* password, const char* tag)
            : ssid(ssid), password(password), tag(tag) {}
        bool start();
};


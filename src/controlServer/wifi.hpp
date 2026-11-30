#pragma once
#include "secrets.hpp"

namespace wifi {
inline constexpr const char* ssid = AP_SSID;
inline constexpr const char* password = AP_PASSWORD;
inline constexpr const char* TAG = "my_wifi";
};

class WiFiManager {
    private:
        bool wifi_init_ap();
    public:
        const char* ssid;
        const char* password;
        const char* tag;
        WiFiManager(const char* ssid, const char* password, const char* tag)
            : ssid(ssid), password(password), tag(tag) {}
        bool wifi_init();
};


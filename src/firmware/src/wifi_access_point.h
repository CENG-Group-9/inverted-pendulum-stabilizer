#pragma once

#include <cstdint>

namespace pendulum::firmware {

struct AccessPointSettings {
    const char* ssid;
    // 8 to 63 characters (WPA2-PSK)
    const char* password;
    std::uint8_t channel;
    std::uint8_t max_connections;
    // Transmit power cap in dBm. A low cap keeps the current peaks small enough for a board fed
    // from a weak USB port; a few metres of range is enough on the bench.
    float max_transmit_power_dbm;
};

// Starts NVS, the network stack and a Wi-Fi access point. The ESP32 is at 192.168.4.1 and
// hands out addresses to the phone and PC over DHCP.
void start_wifi_access_point(const AccessPointSettings& settings);

} // namespace pendulum::firmware

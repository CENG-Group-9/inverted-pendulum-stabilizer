#include "wifi_access_point.h"

#include <algorithm>
#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"wifi"};

void initialize_nvs() {
    // The Wi-Fi driver keeps its calibration data in NVS
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);
}

void log_station_event(void*, esp_event_base_t, int32_t event_id, void* event_data) {
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const auto* event = static_cast<wifi_event_ap_staconnected_t*>(event_data);
        ESP_LOGI(kLogTag, "Station joined, aid=%d", event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const auto* event = static_cast<wifi_event_ap_stadisconnected_t*>(event_data);
        ESP_LOGI(kLogTag, "Station left, aid=%d", event->aid);
    }
}

} // namespace

void start_wifi_access_point(const AccessPointSettings& settings) {
    initialize_nvs();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    // Default access point address: 192.168.4.1/24
    esp_netif_create_default_wifi_ap();

    const wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_config));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &log_station_event, nullptr));

    wifi_config_t wifi_config{};
    const std::size_t ssid_length =
        std::min(std::strlen(settings.ssid), sizeof(wifi_config.ap.ssid));
    std::memcpy(wifi_config.ap.ssid, settings.ssid, ssid_length);
    wifi_config.ap.ssid_len = static_cast<std::uint8_t>(ssid_length);
    std::strncpy(reinterpret_cast<char*>(wifi_config.ap.password), settings.password,
                 sizeof(wifi_config.ap.password) - 1);
    wifi_config.ap.channel = settings.channel;
    wifi_config.ap.max_connection = settings.max_connections;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    // Power save adds latency to every telemetry frame
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    // The driver takes the power in units of 0.25 dBm
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(
        static_cast<std::int8_t>(settings.max_transmit_power_dbm * 4.0F)));

    ESP_LOGI(kLogTag, "Access point \"%s\" on channel %u, address 192.168.4.1", settings.ssid,
             static_cast<unsigned>(settings.channel));
}

} // namespace pendulum::firmware

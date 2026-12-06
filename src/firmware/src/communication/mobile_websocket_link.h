#pragma once

#include <atomic>

#include "esp_err.h"
#include "esp_http_server.h"
#include "text_link.h"

namespace pendulum::firmware {

struct MobileLinkConfig {
    const char* ssid;
    // WPA2 için en az 8 karakter
    const char* password;
    std::uint8_t channel;
};

// Mobil bağlantı: ESP32-S3 kendi Wi-Fi ağını açar (192.168.4.1) ve ws://192.168.4.1:80/ws adresinde WebSocket sunar.
// Bir WebSocket mesajı bir ya da daha çok '\n' ile biten satırdır. Aynı anda tek istemci: son bağlanan kazanır.
class MobileWebSocketLink final : public ITextLink {
public:
    MobileWebSocketLink(ILineSink& line_sink, const MobileLinkConfig& config);
    ~MobileWebSocketLink() override;

    MobileWebSocketLink(const MobileWebSocketLink&) = delete;
    MobileWebSocketLink& operator=(const MobileWebSocketLink&) = delete;
    MobileWebSocketLink(MobileWebSocketLink&&) = delete;
    MobileWebSocketLink& operator=(MobileWebSocketLink&&) = delete;

    // Wi-Fi erişim noktasını ve HTTP sunucusunu açar; hata olursa false döner (kontrol döngüsü etkilenmez)
    [[nodiscard]] bool start();

    void send(std::string_view text) override;
    [[nodiscard]] bool is_connected() const override;

private:
    [[nodiscard]] esp_err_t start_wifi_access_point();
    [[nodiscard]] esp_err_t start_server();

    static esp_err_t websocket_handler(httpd_req_t* request);
    static void close_handler(httpd_handle_t server, int socket_fd);
    static void send_work(void* argument);

    ILineSink& line_sink_;
    MobileLinkConfig config_;
    httpd_handle_t server_{nullptr};
    std::atomic<int> client_fd_{-1};
};

} // namespace pendulum::firmware

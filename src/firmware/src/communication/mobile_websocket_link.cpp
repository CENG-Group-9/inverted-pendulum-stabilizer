#include "mobile_websocket_link.h"

#include <unistd.h>

#include <cstdlib>
#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "wire_protocol.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"mobile_link"};
// Telefon ve yedek bir cihaz
constexpr std::uint8_t kMaxStations{2};
// Bir WebSocket mesajı en fazla birkaç komut satırı taşır
constexpr std::size_t kMaxFrameBytes{512};
// HTTP sunucusu Wi-Fi ile aynı çekirdekte kalır; kontrol döngüsü çekirdek 1'de
constexpr BaseType_t kServerCore{0};

// Sunucu görevine devredilen tek gönderim
struct SendJob {
    httpd_handle_t server;
    int socket_fd;
    std::size_t length;
    std::atomic<int>* client_fd;
    char text[1];
};

} // namespace

MobileWebSocketLink::MobileWebSocketLink(ILineSink& line_sink, const MobileLinkConfig& config)
    : line_sink_{line_sink}, config_{config} {}

MobileWebSocketLink::~MobileWebSocketLink() {
    if (server_ != nullptr) {
        httpd_stop(server_);
    }
}

bool MobileWebSocketLink::start() {
    esp_err_t result{start_wifi_access_point()};
    if (result != ESP_OK) {
        ESP_LOGE(kLogTag, "Wi-Fi access point could not start: %s", esp_err_to_name(result));
        return false;
    }
    result = start_server();
    if (result != ESP_OK) {
        ESP_LOGE(kLogTag, "WebSocket server could not start: %s", esp_err_to_name(result));
        return false;
    }
    ESP_LOGI(kLogTag, "Wi-Fi \"%s\" open; mobile app connects to ws://192.168.4.1:80/ws", config_.ssid);
    return true;
}

esp_err_t MobileWebSocketLink::start_wifi_access_point() {
    // Wi-Fi sürücüsü kalibrasyon verisini NVS'de tutar
    esp_err_t result{nvs_flash_init()};
    if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        result = nvs_flash_erase();
        if (result != ESP_OK) {
            return result;
        }
        result = nvs_flash_init();
    }
    if (result != ESP_OK) {
        return result;
    }

    result = esp_netif_init();
    if (result != ESP_OK) {
        return result;
    }
    result = esp_event_loop_create_default();
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        return result;
    }
    // Varsayılan AP arayüzü 192.168.4.1 adresini ve DHCP sunucusunu açar
    if (esp_netif_create_default_wifi_ap() == nullptr) {
        return ESP_FAIL;
    }

    const wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    result = esp_wifi_init(&init_config);
    if (result != ESP_OK) {
        return result;
    }

    wifi_config_t access_point_config{};
    const std::size_t ssid_length{std::strlen(config_.ssid)};
    const std::size_t password_length{std::strlen(config_.password)};
    if (ssid_length == 0 || ssid_length > sizeof(access_point_config.ap.ssid) ||
        password_length < 8 || password_length >= sizeof(access_point_config.ap.password)) {
        return ESP_ERR_INVALID_ARG;
    }
    std::memcpy(access_point_config.ap.ssid, config_.ssid, ssid_length);
    access_point_config.ap.ssid_len = static_cast<std::uint8_t>(ssid_length);
    std::memcpy(access_point_config.ap.password, config_.password, password_length);
    access_point_config.ap.channel = config_.channel;
    access_point_config.ap.max_connection = kMaxStations;
    access_point_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    access_point_config.ap.pmf_cfg.required = false;

    result = esp_wifi_set_mode(WIFI_MODE_AP);
    if (result != ESP_OK) {
        return result;
    }
    result = esp_wifi_set_config(WIFI_IF_AP, &access_point_config);
    if (result != ESP_OK) {
        return result;
    }
    return esp_wifi_start();
}

esp_err_t MobileWebSocketLink::start_server() {
    httpd_config_t server_config = HTTPD_DEFAULT_CONFIG();
    server_config.core_id = kServerCore;
    server_config.server_port = 80;
    // Bağlantı koptuğunda istemci unutulsun diye kapanış burada yakalanır
    server_config.global_user_ctx = this;
    server_config.global_user_ctx_free_fn = [](void*) {};
    server_config.close_fn = close_handler;

    esp_err_t result{httpd_start(&server_, &server_config)};
    if (result != ESP_OK) {
        server_ = nullptr;
        return result;
    }

    const httpd_uri_t websocket_uri{
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = websocket_handler,
        .user_ctx = this,
        .is_websocket = true,
        .handle_ws_control_frames = false,
        .supported_subprotocol = nullptr,
    };
    result = httpd_register_uri_handler(server_, &websocket_uri);
    if (result != ESP_OK) {
        httpd_stop(server_);
        server_ = nullptr;
    }
    return result;
}

esp_err_t MobileWebSocketLink::websocket_handler(httpd_req_t* request) {
    auto* link{static_cast<MobileWebSocketLink*>(request->user_ctx)};
    const int socket_fd{httpd_req_to_sockfd(request)};

    // İlk GET, WebSocket el sıkışmasıdır; bu istemci artık hedef alıcıdır
    if (request->method == HTTP_GET) {
        link->client_fd_.store(socket_fd);
        ESP_LOGI(kLogTag, "Mobile client connected (fd %d)", socket_fd);
        return ESP_OK;
    }

    httpd_ws_frame_t frame{};
    frame.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t result{httpd_ws_recv_frame(request, &frame, 0)};
    if (result != ESP_OK) {
        return result;
    }
    if (frame.len == 0) {
        return ESP_OK;
    }
    if (frame.len > kMaxFrameBytes) {
        // Bağlantı kapatılır; bu boyutta bir mesaj protokolde yoktur
        return ESP_ERR_INVALID_SIZE;
    }

    std::uint8_t payload[kMaxFrameBytes + 1]{};
    frame.payload = payload;
    result = httpd_ws_recv_frame(request, &frame, frame.len);
    if (result != ESP_OK) {
        return result;
    }
    if (frame.type != HTTPD_WS_TYPE_TEXT) {
        return ESP_OK;
    }

    link->client_fd_.store(socket_fd);
    std::string_view remaining{reinterpret_cast<const char*>(payload), frame.len};
    while (!remaining.empty()) {
        const std::size_t newline{remaining.find('\n')};
        const std::string_view line{remaining.substr(0, newline)};
        if (!line.empty()) {
            link->line_sink_.on_line(CommandSource::Mobile, line);
        }
        if (newline == std::string_view::npos) {
            break;
        }
        remaining.remove_prefix(newline + 1);
    }
    return ESP_OK;
}

void MobileWebSocketLink::close_handler(httpd_handle_t server, int socket_fd) {
    auto* link{static_cast<MobileWebSocketLink*>(httpd_get_global_user_ctx(server))};
    if (link != nullptr) {
        int expected{socket_fd};
        if (link->client_fd_.compare_exchange_strong(expected, -1)) {
            ESP_LOGI(kLogTag, "Mobile client disconnected (fd %d)", socket_fd);
        }
    }
    // close_fn verildiğinde soketi sunucu değil biz kapatırız
    close(socket_fd);
}

void MobileWebSocketLink::send(std::string_view text) {
    const int socket_fd{client_fd_.load()};
    if (server_ == nullptr || socket_fd < 0 || text.empty()) {
        return;
    }
    // Soket yalnızca sunucu görevinden yazılır; gönderim oraya iş olarak devredilir
    auto* job{static_cast<SendJob*>(std::malloc(sizeof(SendJob) + text.size()))};
    if (job == nullptr) {
        return;
    }
    job->server = server_;
    job->socket_fd = socket_fd;
    job->length = text.size();
    job->client_fd = &client_fd_;
    std::memcpy(job->text, text.data(), text.size());
    if (httpd_queue_work(server_, send_work, job) != ESP_OK) {
        std::free(job);
    }
}

void MobileWebSocketLink::send_work(void* argument) {
    auto* job{static_cast<SendJob*>(argument)};
    if (httpd_ws_get_fd_info(job->server, job->socket_fd) == HTTPD_WS_CLIENT_WEBSOCKET) {
        httpd_ws_frame_t frame{};
        frame.final = true;
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = reinterpret_cast<std::uint8_t*>(job->text);
        frame.len = job->length;
        if (httpd_ws_send_frame_async(job->server, job->socket_fd, &frame) != ESP_OK) {
            int expected{job->socket_fd};
            job->client_fd->compare_exchange_strong(expected, -1);
        }
    } else {
        int expected{job->socket_fd};
        job->client_fd->compare_exchange_strong(expected, -1);
    }
    std::free(job);
}

bool MobileWebSocketLink::is_connected() const {
    return client_fd_.load() >= 0;
}

} // namespace pendulum::firmware

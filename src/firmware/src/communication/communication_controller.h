#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "control_core.h"
#include "esp_err.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "state_controller.h"
#include "wire_protocol.h"

// ==== Bağlantı arayüzleri ====

namespace pendulum::firmware {

// Bir bağlantıdan gelen tam satırı alan taraf (Communication Controller)
class ILineSink {
public:
    virtual ~ILineSink() = default;
    // Bağlantının kendi görevinden çağrılır; hızlı dönmelidir
    virtual void on_line(CommandSource source, std::string_view line) = 0;

protected:
    ILineSink() = default;
    ILineSink(const ILineSink&) = default;
    ILineSink& operator=(const ILineSink&) = default;
};

// Satır tabanlı metin bağlantısı (PC USB seri, mobil WebSocket)
class ITextLink {
public:
    virtual ~ITextLink() = default;
    // Yalnızca Communication Controller görevinden çağrılır; metin bir ya da daha çok '\n' ile biten satırdır
    virtual void send(std::string_view text) = 0;
    [[nodiscard]] virtual bool is_connected() const = 0;

protected:
    ITextLink() = default;
    ITextLink(const ITextLink&) = default;
    ITextLink& operator=(const ITextLink&) = default;
};

} // namespace pendulum::firmware

// ==== PcSerialLink (USB seri) ====

namespace pendulum::firmware {

// PC bağlantısı: DevKitC-1'in "UART" USB portu (CP2102, UART0, 115200).
// Konsol ile aynı port: ESP_LOG satırları da buradan çıkar; PC GUI sayı ile başlamayan satırları yok sayar.
class PcSerialLink final : public ITextLink {
public:
    explicit PcSerialLink(ILineSink& line_sink);
    ~PcSerialLink() override;

    PcSerialLink(const PcSerialLink&) = delete;
    PcSerialLink& operator=(const PcSerialLink&) = delete;
    PcSerialLink(PcSerialLink&&) = delete;
    PcSerialLink& operator=(PcSerialLink&&) = delete;

    void start();

    void send(std::string_view text) override;
    // USB seri bağlantısının açık olup olmadığı anlaşılamaz; her zaman gönderilir
    [[nodiscard]] bool is_connected() const override;

private:
    static void task_entry(void* argument);
    void run();

    ILineSink& line_sink_;
    TaskHandle_t task_handle_{nullptr};
    char line_buffer_[protocol::kMaxLineLength + 1]{};
    std::size_t line_length_{0};
    bool is_line_too_long_{false};
};

} // namespace pendulum::firmware

// ==== MobileWebSocketLink (Wi-Fi + WebSocket) ====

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

// ==== CommunicationController ====

namespace pendulum::firmware {

// Communication Controller: state stream'i PC ve mobile metin protokolüyle yayınlar,
// iki taraftan gelen komutları çözüp State Controller'ın komut kuyruğuna iletir.
// Ack'ler komutun kontrol döngüsünde gerçekten işlenmesinden sonra, state stream'deki sonuçtan üretilir.
class CommunicationController final : public ILineSink {
public:
    // state_queue: StateStream::subscribe(n > 1) ile açılmış kuyruk
    CommunicationController(StateController& state_controller, QueueHandle_t state_queue);
    ~CommunicationController() override;

    CommunicationController(const CommunicationController&) = delete;
    CommunicationController& operator=(const CommunicationController&) = delete;
    CommunicationController(CommunicationController&&) = delete;
    CommunicationController& operator=(CommunicationController&&) = delete;

    // start() öncesinde çağrılır; nullptr bağlantı kapalı demektir
    void attach_link(CommandSource source, ITextLink* link);

    void start();

    // Bağlantıların görevlerinden çağrılır; satır kuyruğa kopyalanır, işleme bu görevde yapılır
    void on_line(CommandSource source, std::string_view line) override;

private:
    struct IncomingLine {
        CommandSource source;
        std::uint8_t length;
        char text[protocol::kMaxLineLength];
    };

    static void task_entry(void* argument);
    void run();
    void handle_line(const IncomingLine& line);
    void handle_sample(const StateSample& sample);
    void publish_telemetry(std::int64_t now_microseconds);
    void send_to(CommandSource source, std::string_view text);
    void broadcast(std::string_view text);
    void send_ack(CommandSource source, std::uint32_t id, const protocol::AckResult& result);
    void send_status(CommandSource source);
    void send_help(CommandSource source);

    StateController& state_controller_;
    QueueHandle_t state_queue_;
    QueueHandle_t incoming_queue_{nullptr};
    TaskHandle_t task_handle_{nullptr};

    static constexpr std::size_t kSourceCount{3};
    ITextLink* links_[kSourceCount]{};

    bool has_sample_{false};
    StateSample latest_sample_{};
    std::uint32_t skipped_sample_count_{0};
    std::int64_t last_telemetry_microseconds_{0};
    std::int64_t last_mode_microseconds_{0};
    ControlMode last_sent_mode_{ControlMode::Disarmed};
    bool has_sent_mode_{false};
};

} // namespace pendulum::firmware

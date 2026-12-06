#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "state.h"

// PC ve mobil ile ortak metin protokolü; donanım bilmez, yerelde test edilir.
//
// Cihazdan giden satırlar:
//   <x_m>,<v_mps>,<angle_rad>,<omega_radps>    telemetri (50 Hz)
//   mode,<idle|stabilize|drive|fault>          mod (değişince ve 0,5 sn'de bir)
//   fault,<ad>                                 hata adı (hata varken moddan hemen sonra)
//   ack,<id>,1 | ack,<id>,0,<neden>            id'li komutun sonucu
//
// Cihaza gelen satırlar:
//   heartbeat                                  operatör bağlı
//   swing_up,<id> | hold_upright,<id>          başlat
//   idle,<id>                                  çalışıyorsa durdur, hatadaysa hatayı temizle
//   emergency_stop,<id>                        durdur
//   drive,<id>,<m/s>                           manuel sürüş yönü (işaret kullanılır)
//   set_target,<id>,<m>                        henüz desteklenmiyor, reddedilir
//   C,<n>                                      PC GUI denetleyici seçimi; derleme profili sabit olduğu için yok sayılır
//   start | stop | clear | status | help       terminalden elle kullanım
namespace pendulum::firmware::protocol {

inline constexpr std::size_t kMaxLineLength{128};

enum class WireCommandKind {
    Unknown,
    Heartbeat,
    SwingUp,
    HoldUpright,
    Idle,
    EmergencyStop,
    Drive,
    SetTarget,
    SelectController,
    Start,
    Stop,
    ClearFault,
    Status,
    Help,
};

struct WireCommand {
    WireCommandKind kind;
    bool has_id;
    std::uint32_t id;
    // drive için m/s, set_target için m, C için seçilen numara
    float value;
};

// Tek satırı çözer; bozuk satır Unknown döner, asla istisna atmaz
[[nodiscard]] WireCommand parse_command_line(std::string_view line);

enum class ImmediateAck {
    // Ack, komut kontrol döngüsünde işlendikten sonra state stream'den üretilir
    None,
    Accept,
    Reject,
};

// Bir protokol komutunun kontrol döngüsüne nasıl iletileceği
struct CommandPlan {
    // Sırayla gönderilecek komutlar; ack yalnızca sonuncusuna bağlanır
    OperatorCommand commands[2];
    std::size_t command_count;
    // Komut kontrol döngüsüne gitmeden cevaplanıyorsa
    ImmediateAck immediate_ack;
    const char* reject_reason;
};

// current_mode: son state örneğindeki mod
[[nodiscard]] CommandPlan plan_command(const WireCommand& command, ControlMode current_mode);

struct AckResult {
    bool is_accepted;
    // Kabul edildiyse nullptr
    const char* reason;
};

// Kontrol döngüsünün işlediği komuttan ack sonucu üretir
[[nodiscard]] AckResult evaluate_ack(const HandledCommand& handled_command);

[[nodiscard]] const char* wire_mode_name(ControlMode mode, bool is_balance_profile);
[[nodiscard]] const char* wire_fault_name(ControlFault fault, SafetyFault safety_fault);
[[nodiscard]] const char* wire_start_rejection_name(StartRejection rejection);

// Satırları buffer'a yazar ve yazılan bayt sayısını döndürür (sonda '\n' var, '\0' sayılmaz).
// Sığmazsa 0 döner ve buffer boş string olur.
std::size_t format_telemetry_line(const PlantState& state, float pulley_radius_meters, char* buffer,
                                  std::size_t buffer_size);
std::size_t format_ack_line(std::uint32_t id, const AckResult& result, char* buffer, std::size_t buffer_size);
std::size_t format_mode_line(ControlMode mode, bool is_balance_profile, char* buffer, std::size_t buffer_size);
std::size_t format_fault_line(ControlFault fault, SafetyFault safety_fault, char* buffer, std::size_t buffer_size);

} // namespace pendulum::firmware::protocol

// ======================================================================
// Aşağısı yalnızca ESP-IDF derlemesinde vardır (FreeRTOS, sürücüler, Wi-Fi).
// Bilgisayardaki birim testleri (pio test -e native) yalnızca yukarıdaki saf mantığı görür.
// ======================================================================
#if defined(ESP_PLATFORM)

#include <atomic>

#include "esp_err.h"
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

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

namespace pendulum::firmware {

// USB seri konsolundan tuşla komut alır ve renkli durum yazar (config::PcLinkMode::BenchConsole).
// Bu yalnızca bench arayüzüdür, GUI protokolü değildir; durumu state stream'den okur.
class OperatorConsole final {
public:
    // state_mailbox: StateStream::subscribe(1) ile açılmış posta kutusu
    OperatorConsole(StateController& state_controller, QueueHandle_t state_mailbox);
    ~OperatorConsole();

    OperatorConsole(const OperatorConsole&) = delete;
    OperatorConsole& operator=(const OperatorConsole&) = delete;
    OperatorConsole(OperatorConsole&&) = delete;
    OperatorConsole& operator=(OperatorConsole&&) = delete;

    void start();

private:
    static void task_entry(void* argument);
    void run();
    enum class EscapeState { None, GotEscape, GotBracket };

    void handle_character(int character);
    void handle_arrow_key(int final_character);
    [[nodiscard]] bool post_command_checked(OperatorCommand command);
    void post_and_report(OperatorCommand command);
    void print_help() const;
    void print_status();
    [[nodiscard]] StateSample latest_sample() const;

    StateController& state_controller_;
    QueueHandle_t state_mailbox_;
    TaskHandle_t task_handle_{nullptr};
    EscapeState escape_state_{EscapeState::None};
    std::int32_t previous_cart_count_{0};
    std::int32_t previous_pendulum_count_{0};
};

} // namespace pendulum::firmware

#endif // ESP_PLATFORM

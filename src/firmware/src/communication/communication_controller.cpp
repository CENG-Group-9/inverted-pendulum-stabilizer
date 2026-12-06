#include "communication_controller.h"


#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

#include "control_config.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "wire_protocol.h"

// ==== PcSerialLink (USB seri) ====

namespace pendulum::firmware {

namespace {

constexpr const char* kPcLinkLogTag{"pc_link"};
constexpr std::uint32_t kPcLinkTaskStackBytes{4096};
constexpr UBaseType_t kPcLinkTaskPriority{2};
constexpr BaseType_t kPcLinkTaskCore{0};
// Konsol okuması bloklamaz; gelen bayt yoksa bu kadar beklenir
constexpr std::uint32_t kPcLinkPollPeriodMs{5};

} // namespace

PcSerialLink::PcSerialLink(ILineSink& line_sink) : line_sink_{line_sink} {}

PcSerialLink::~PcSerialLink() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void PcSerialLink::start() {
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "pc_link", kPcLinkTaskStackBytes, this, kPcLinkTaskPriority, &task_handle_, kPcLinkTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kPcLinkLogTag, "PC link task could not be created");
    }
}

void PcSerialLink::send(std::string_view text) {
    // stdout kilitlidir: satır ESP_LOG çıktısıyla karışmaz
    std::fwrite(text.data(), 1, text.size(), stdout);
    std::fflush(stdout);
}

bool PcSerialLink::is_connected() const {
    return true;
}

void PcSerialLink::task_entry(void* argument) {
    static_cast<PcSerialLink*>(argument)->run();
}

void PcSerialLink::run() {
    for (;;) {
        const int character{std::getchar()};
        if (character == EOF) {
            vTaskDelay(pdMS_TO_TICKS(kPcLinkPollPeriodMs));
            continue;
        }
        if (character == '\n' || character == '\r') {
            if (!is_line_too_long_ && line_length_ > 0) {
                line_sink_.on_line(CommandSource::Pc, std::string_view{line_buffer_, line_length_});
            }
            line_length_ = 0;
            is_line_too_long_ = false;
            continue;
        }
        // Çok uzun satır sonuna kadar atılır; yarım satır komut sayılmaz
        if (line_length_ >= protocol::kMaxLineLength) {
            is_line_too_long_ = true;
            continue;
        }
        line_buffer_[line_length_++] = static_cast<char>(character);
    }
}

} // namespace pendulum::firmware

// ==== MobileWebSocketLink (Wi-Fi + WebSocket) ====

namespace pendulum::firmware {

namespace {

constexpr const char* kMobileLinkLogTag{"mobile_link"};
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
        ESP_LOGE(kMobileLinkLogTag, "Wi-Fi access point could not start: %s", esp_err_to_name(result));
        return false;
    }
    result = start_server();
    if (result != ESP_OK) {
        ESP_LOGE(kMobileLinkLogTag, "WebSocket server could not start: %s", esp_err_to_name(result));
        return false;
    }
    ESP_LOGI(kMobileLinkLogTag, "Wi-Fi \"%s\" open; mobile app connects to ws://192.168.4.1:80/ws", config_.ssid);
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
        ESP_LOGI(kMobileLinkLogTag, "Mobile client connected (fd %d)", socket_fd);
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
            ESP_LOGI(kMobileLinkLogTag, "Mobile client disconnected (fd %d)", socket_fd);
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

// ==== CommunicationController ====

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"comm"};
constexpr UBaseType_t kIncomingQueueLength{16};
constexpr std::uint32_t kTaskStackBytes{6144};
// Kontrol ve motordan düşük, Wi-Fi'dan düşük öncelik; iletişim gecikebilir, kontrol gecikemez
constexpr UBaseType_t kTaskPriority{4};
constexpr BaseType_t kTaskCore{0};
constexpr std::int64_t kMicrosecondsPerMillisecond{1000};
constexpr std::size_t kLineBytes{96};
constexpr std::size_t kFrameBytes{3 * kLineBytes};

[[nodiscard]] std::size_t source_index(CommandSource source) {
    return static_cast<std::size_t>(source);
}

} // namespace

CommunicationController::CommunicationController(StateController& state_controller, QueueHandle_t state_queue)
    : state_controller_{state_controller},
      state_queue_{state_queue},
      incoming_queue_{xQueueCreate(kIncomingQueueLength, sizeof(IncomingLine))} {}

CommunicationController::~CommunicationController() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
    if (incoming_queue_ != nullptr) {
        vQueueDelete(incoming_queue_);
    }
}

void CommunicationController::attach_link(CommandSource source, ITextLink* link) {
    const std::size_t index{source_index(source)};
    if (index < kSourceCount) {
        links_[index] = link;
    }
}

void CommunicationController::start() {
    if (state_queue_ == nullptr || incoming_queue_ == nullptr) {
        ESP_LOGE(kLogTag, "Queues missing; communication controller not started");
        return;
    }
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "comm", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "Communication task could not be created");
    }
}

void CommunicationController::on_line(CommandSource source, std::string_view line) {
    if (incoming_queue_ == nullptr || line.empty() || line.size() > protocol::kMaxLineLength) {
        return;
    }
    IncomingLine incoming{};
    incoming.source = source;
    incoming.length = static_cast<std::uint8_t>(line.size());
    std::memcpy(incoming.text, line.data(), line.size());
    if (xQueueSend(incoming_queue_, &incoming, 0) != pdTRUE) {
        ESP_LOGW(kLogTag, "Incoming line queue full; line dropped");
    }
}

void CommunicationController::task_entry(void* argument) {
    static_cast<CommunicationController*>(argument)->run();
}

void CommunicationController::run() {
    const std::int64_t telemetry_period_microseconds{config::kTelemetryPeriodMs * kMicrosecondsPerMillisecond};
    for (;;) {
        // Komut gelince hemen uyanılır; gelmezse bir sonraki telemetri zamanına kadar beklenir
        const std::int64_t now_before_wait{esp_timer_get_time()};
        const std::int64_t wait_microseconds{
            last_telemetry_microseconds_ + telemetry_period_microseconds - now_before_wait};
        const TickType_t wait_ticks{wait_microseconds > 0
                                        ? pdMS_TO_TICKS(static_cast<std::uint32_t>(wait_microseconds /
                                                                                   kMicrosecondsPerMillisecond))
                                        : 0};
        IncomingLine incoming{};
        if (xQueueReceive(incoming_queue_, &incoming, wait_ticks) == pdTRUE) {
            handle_line(incoming);
            while (xQueueReceive(incoming_queue_, &incoming, 0) == pdTRUE) {
                handle_line(incoming);
            }
        }

        // Ack'ler kaçmasın diye her örnek işlenir; telemetri ise yalnızca en sondan gönderilir
        StateSample sample{};
        while (xQueueReceive(state_queue_, &sample, 0) == pdTRUE) {
            handle_sample(sample);
        }

        const std::int64_t now_microseconds{esp_timer_get_time()};
        if (now_microseconds - last_telemetry_microseconds_ >= telemetry_period_microseconds) {
            last_telemetry_microseconds_ = now_microseconds;
            publish_telemetry(now_microseconds);
        }
    }
}

void CommunicationController::handle_line(const IncomingLine& line) {
    const std::string_view text{line.text, line.length};
    const protocol::WireCommand command{protocol::parse_command_line(text)};

    switch (command.kind) {
    case protocol::WireCommandKind::Unknown:
        if (line.source != CommandSource::Mobile) {
            send_to(line.source, "# unknown command; type help\n");
        }
        return;
    case protocol::WireCommandKind::Status:
        send_status(line.source);
        return;
    case protocol::WireCommandKind::Help:
        send_help(line.source);
        return;
    case protocol::WireCommandKind::SelectController:
        // Denetleyici derleme profiliyle seçilir (control_config.h); çalışırken değiştirilmez
        ESP_LOGI(kLogTag, "Controller selection %d ignored; profile is fixed at build time",
                 static_cast<int>(command.value));
        return;
    default:
        break;
    }

    const ControlMode current_mode{has_sample_ ? latest_sample_.outputs.mode : ControlMode::Disarmed};
    const protocol::CommandPlan plan{protocol::plan_command(command, current_mode)};

    if (plan.immediate_ack != protocol::ImmediateAck::None) {
        if (command.has_id) {
            send_ack(line.source, command.id,
                     protocol::AckResult{plan.immediate_ack == protocol::ImmediateAck::Accept, plan.reject_reason});
        }
        return;
    }

    for (std::size_t index{0}; index < plan.command_count; ++index) {
        const bool is_last{index + 1 == plan.command_count};
        const CommandRequest request{plan.commands[index], command.id, command.has_id && is_last, line.source};
        if (!state_controller_.post_command(request)) {
            ESP_LOGW(kLogTag, "Command queue full; command dropped");
            if (command.has_id) {
                send_ack(line.source, command.id, protocol::AckResult{false, "queue_full"});
            }
            return;
        }
    }
}

void CommunicationController::handle_sample(const StateSample& sample) {
    if (has_sample_ && sample.sequence != latest_sample_.sequence + 1) {
        skipped_sample_count_ += sample.sequence - latest_sample_.sequence - 1;
    }
    latest_sample_ = sample;
    has_sample_ = true;

    if (sample.has_handled_command && sample.handled_command.request.wants_ack) {
        send_ack(sample.handled_command.request.source, sample.handled_command.request.id,
                 protocol::evaluate_ack(sample.handled_command));
    }
}

void CommunicationController::publish_telemetry(std::int64_t now_microseconds) {
    if (!has_sample_) {
        return;
    }
    const ControlOutputs& outputs{latest_sample_.outputs};
    char frame[kFrameBytes]{};
    std::size_t length{0};

    // Mod değişince hemen, değişmese de periyodik olarak bildirilir (mobil uygulama eski modu bir süre sonra unutur)
    const bool is_mode_due{!has_sent_mode_ || outputs.mode != last_sent_mode_ ||
                           now_microseconds - last_mode_microseconds_ >=
                               config::kModeRepeatPeriodMs * kMicrosecondsPerMillisecond};
    if (is_mode_due) {
        length += protocol::format_mode_line(outputs.mode, config::kIsBalanceProfile, frame + length,
                                             sizeof(frame) - length);
        if (outputs.mode == ControlMode::Faulted) {
            length += protocol::format_fault_line(outputs.fault, outputs.safety_fault, frame + length,
                                                  sizeof(frame) - length);
        }
        last_sent_mode_ = outputs.mode;
        last_mode_microseconds_ = now_microseconds;
        has_sent_mode_ = true;
    }
    length += protocol::format_telemetry_line(outputs.plant_state, hardware::kPulleyRadiusMeters, frame + length,
                                              sizeof(frame) - length);
    if (length > 0) {
        broadcast(std::string_view{frame, length});
    }
}

void CommunicationController::send_to(CommandSource source, std::string_view text) {
    const std::size_t index{source_index(source)};
    if (index < kSourceCount && links_[index] != nullptr) {
        links_[index]->send(text);
    }
}

void CommunicationController::broadcast(std::string_view text) {
    for (ITextLink* link : links_) {
        if (link != nullptr && link->is_connected()) {
            link->send(text);
        }
    }
}

void CommunicationController::send_ack(CommandSource source, std::uint32_t id, const protocol::AckResult& result) {
    char line[kLineBytes]{};
    const std::size_t length{protocol::format_ack_line(id, result, line, sizeof(line))};
    if (length > 0) {
        send_to(source, std::string_view{line, length});
    }
}

void CommunicationController::send_status(CommandSource source) {
    if (!has_sample_) {
        send_to(source, "# no state sample yet\n");
        return;
    }
    const StateSample& sample{latest_sample_};
    const ControlOutputs& outputs{sample.outputs};
    char text[256]{};
    const int written{std::snprintf(
        text, sizeof(text),
        "# mode=%s fault=%s safety=%s motor=%s target=%+.2f applied=%+.2f cart=%ld (%+.2f rad) "
        "pendulum=%ld (%s %+.3f rad) z=%lu overrun=%lu skipped=%lu\n",
        to_string(outputs.mode), to_string(outputs.fault), to_string(outputs.safety_fault),
        sample.is_motor_enabled ? "on" : "off", static_cast<double>(outputs.target_duty_ratio),
        static_cast<double>(sample.applied_duty_ratio), static_cast<long>(sample.cart_encoder.raw_count),
        static_cast<double>(outputs.plant_state.cart_shaft_position_radians),
        static_cast<long>(sample.pendulum_encoder.raw_count), outputs.is_pendulum_angle_known ? "known" : "unknown",
        static_cast<double>(outputs.plant_state.pendulum_angle_radians),
        static_cast<unsigned long>(sample.pendulum_encoder.index_event_count),
        static_cast<unsigned long>(sample.overrun_count), static_cast<unsigned long>(skipped_sample_count_))};
    if (written > 0) {
        const std::size_t length{static_cast<std::size_t>(written) < sizeof(text) ? static_cast<std::size_t>(written)
                                                                                  : sizeof(text) - 1};
        send_to(source, std::string_view{text, length});
    }
}

void CommunicationController::send_help(CommandSource source) {
    send_to(source, "# commands: start | stop | clear | status | heartbeat | drive,<id>,<m/s> | "
                    "swing_up,<id> | hold_upright,<id> | idle,<id> | emergency_stop,<id>\n");
}

} // namespace pendulum::firmware

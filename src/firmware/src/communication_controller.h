#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "state_controller.h"
#include "text_link.h"
#include "wire_protocol.h"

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

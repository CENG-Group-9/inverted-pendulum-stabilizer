#include "communication_controller.h"

#include <cstdio>
#include <cstring>

#include "control_config.h"
#include "esp_log.h"
#include "esp_timer.h"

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

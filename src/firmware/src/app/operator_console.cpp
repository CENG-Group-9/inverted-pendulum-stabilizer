#include "app/operator_console.h"

#include <cstddef>
#include <cstdio>

#include "esp_log.h"
#include "esp_timer.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"console"};
constexpr std::uint32_t kTaskStackBytes{4096};
constexpr UBaseType_t kTaskPriority{1};
constexpr BaseType_t kTaskCore{0};
constexpr std::uint32_t kPollPeriodMs{20};
constexpr std::int64_t kRunningStatusPeriodMicroseconds{500000};
constexpr std::int64_t kIdleStatusPeriodMicroseconds{2000000};
constexpr float kDegreesPerRadian{57.2957795F};
constexpr float kPercentPerRatio{100.0F};
constexpr std::size_t kAngleTextCapacity{24};

} // namespace

OperatorConsole::OperatorConsole(ControlTask& control_task) : control_task_{control_task} {}

OperatorConsole::~OperatorConsole() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void OperatorConsole::start() {
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "console", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "Console task could not be created");
    }
}

void OperatorConsole::task_entry(void* argument) {
    static_cast<OperatorConsole*>(argument)->run();
}

void OperatorConsole::run() {
    print_help();
    std::int64_t last_status_microseconds{esp_timer_get_time()};
    for (;;) {
        const int character{getchar()};
        if (character != EOF) {
            handle_character(character);
            continue;
        }

        const std::int64_t now_microseconds{esp_timer_get_time()};
        const bool is_running{control_task_.snapshot().outputs.mode == ControlMode::Running};
        const std::int64_t status_period{is_running ? kRunningStatusPeriodMicroseconds : kIdleStatusPeriodMicroseconds};
        if (now_microseconds - last_status_microseconds >= status_period) {
            last_status_microseconds = now_microseconds;
            print_status();
        }
        vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
    }
}

void OperatorConsole::handle_character(int character) {
    // Ok tuşları ESC [ A/B/C/D (ya da ESC O A/B/C/D) olarak gelir
    constexpr int kEscape{0x1B};
    switch (escape_state_) {
    case EscapeState::None:
        if (character == kEscape) {
            escape_state_ = EscapeState::GotEscape;
            return;
        }
        break;
    case EscapeState::GotEscape:
        escape_state_ = (character == '[' || character == 'O') ? EscapeState::GotBracket : EscapeState::None;
        if (escape_state_ == EscapeState::GotBracket) {
            return;
        }
        break;
    case EscapeState::GotBracket:
        escape_state_ = EscapeState::None;
        handle_arrow_key(character);
        return;
    }

    OperatorCommand command{OperatorCommand::None};
    switch (character) {
    case 'a':
        command = OperatorCommand::Start;
        break;
    case 's':
    case 'x':
    case ' ':
        command = OperatorCommand::Stop;
        break;
    case 'r':
        command = OperatorCommand::ClearFault;
        break;
    case 'h':
        command = OperatorCommand::Heartbeat;
        break;
    case '?':
        print_help();
        return;
    default:
        return;
    }

    post_and_report(command);
}

void OperatorConsole::handle_arrow_key(int final_character) {
    OperatorCommand command{OperatorCommand::None};
    switch (final_character) {
    case 'A':
        command = OperatorCommand::SpeedUp;
        break;
    case 'B':
        command = OperatorCommand::SpeedDown;
        break;
    case 'C':
        command = OperatorCommand::JogRight;
        break;
    case 'D':
        command = OperatorCommand::JogLeft;
        break;
    default:
        return;
    }

    // Hata varken ok tuşları hareket ettirmez; önce hata operatör onayıyla temizlenmelidir
    const ControlMode mode{control_task_.snapshot().outputs.mode};
    if (mode == ControlMode::Faulted) {
        std::printf("FAULT active: press r to clear it first (cart must be centered)\n");
        std::fflush(stdout);
        return;
    }
    // Ok tuşu çalışmıyorken sürüşü otomatik başlatır
    if (mode == ControlMode::Disarmed && !post_command_checked(OperatorCommand::Start)) {
        return;
    }
    // Tuş basılı tutulunca olaylar saniyede onlarca kez gelir; yön komutlarında her seferinde durum yazılmaz
    const bool is_direction{command == OperatorCommand::JogRight || command == OperatorCommand::JogLeft};
    if (is_direction) {
        static_cast<void>(post_command_checked(command));
        return;
    }
    post_and_report(command);
}

bool OperatorConsole::post_command_checked(OperatorCommand command) {
    if (!control_task_.post_command(command)) {
        ESP_LOGW(kLogTag, "Command queue full, command dropped");
        return false;
    }
    return true;
}

void OperatorConsole::post_and_report(OperatorCommand command) {
    if (!post_command_checked(command)) {
        return;
    }
    if (command == OperatorCommand::Start) {
        // Kontrol döngüsünün komutu işlemesi için birkaç adım beklenir
        vTaskDelay(pdMS_TO_TICKS(50));
        const ControlSnapshot snapshot{control_task_.snapshot()};
        if (snapshot.last_start_rejection != StartRejection::None) {
            std::printf("Start rejected: %s\n", to_string(snapshot.last_start_rejection));
            std::fflush(stdout);
            return;
        }
    }
    // Komutun işlenmesi için bir kontrol adımı beklenir, sonra durum yazılır
    vTaskDelay(pdMS_TO_TICKS(20));
    print_status();
}

void OperatorConsole::print_help() const {
    std::printf("\nCOMMANDS\n"
                "  → ←         hold: move, release: stop\n"
                "  ↑ ↓         speed up / slow down\n"
                "  a           start\n"
                "  space, s    stop\n"
                "  r           clear fault (cart must be centered)\n"
                "  h           heartbeat + status\n"
                "  ?           help\n");
    std::fflush(stdout);
}

void OperatorConsole::print_status() const {
    const ControlSnapshot snapshot{control_task_.snapshot()};
    const ControlOutputs& outputs{snapshot.outputs};
    const PlantState& plant{outputs.plant_state};

    const char* mode_text{"RUNNING"};
    if (outputs.mode == ControlMode::Disarmed) {
        mode_text = "STOPPED";
    } else if (outputs.mode == ControlMode::Faulted) {
        mode_text = "FAULT";
    }

    std::printf("\nSTATUS   : %s | motor %s", mode_text,
                snapshot.is_motor_enabled ? "on" : "off");
    // Hız ayarı sadece manuel sürüşte vardır
    if (outputs.speed_setting_ratio > 0.0F) {
        std::printf(" | speed %%%.0f",
                    static_cast<double>(outputs.speed_setting_ratio * kPercentPerRatio));
    }
    if (outputs.fault != ControlFault::None) {
        std::printf(" | fault: %s", to_string(outputs.fault));
    }
    if (outputs.safety_fault != SafetyFault::None) {
        std::printf(" (%s)", to_string(outputs.safety_fault));
    }
    std::printf("\n");

    std::printf("CART     : count %ld | position %+.2f rad | speed %+.2f rad/s\n",
                static_cast<long>(snapshot.cart_encoder.raw_count),
                static_cast<double>(plant.cart_shaft_position_radians),
                static_cast<double>(plant.cart_shaft_speed_radians_per_second));

    char angle_text[kAngleTextCapacity]{};
    if (outputs.is_pendulum_angle_known) {
        std::snprintf(angle_text, sizeof(angle_text), "%+.1f deg",
                      static_cast<double>(plant.pendulum_angle_radians * kDegreesPerRadian));
    } else {
        std::snprintf(angle_text, sizeof(angle_text), "unknown");
    }
    std::printf("PENDULUM : count %ld | angle %s | speed %+.2f rad/s | Z pulses %lu, Z error %ld\n",
                static_cast<long>(snapshot.pendulum_encoder.raw_count), angle_text,
                static_cast<double>(plant.pendulum_speed_radians_per_second),
                static_cast<unsigned long>(snapshot.pendulum_encoder.index_event_count),
                static_cast<long>(outputs.index_error_counts));
    std::fflush(stdout);
}

} // namespace pendulum::firmware

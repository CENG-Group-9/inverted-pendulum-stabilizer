#include "operator_console.h"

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

// Terminal renkleri (ANSI)
constexpr const char* kColorReset{"\x1b[0m"};
constexpr const char* kColorBold{"\x1b[1m"};
constexpr const char* kColorDim{"\x1b[2m"};
constexpr const char* kColorRed{"\x1b[31m"};
constexpr const char* kColorGreen{"\x1b[32m"};
constexpr const char* kColorYellow{"\x1b[33m"};
constexpr const char* kColorMagenta{"\x1b[35m"};
constexpr const char* kColorCyan{"\x1b[36m"};

} // namespace

OperatorConsole::OperatorConsole(StateController& state_controller, QueueHandle_t state_mailbox)
    : state_controller_{state_controller}, state_mailbox_{state_mailbox} {}

StateSample OperatorConsole::latest_sample() const {
    StateSample sample{};
    sample.outputs.mode = ControlMode::Disarmed;
    if (state_mailbox_ != nullptr) {
        static_cast<void>(xQueuePeek(state_mailbox_, &sample, 0));
    }
    return sample;
}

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
        const bool is_running{latest_sample().outputs.mode == ControlMode::Running};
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
    const ControlMode mode{latest_sample().outputs.mode};
    if (mode == ControlMode::Faulted) {
        std::printf("%s HATA var: önce r ile temizle (araba ortada olmalı)%s\n", kColorRed, kColorReset);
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
    if (!state_controller_.post_command(CommandRequest{command, 0, false, CommandSource::BenchConsole})) {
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
        const StateSample snapshot{latest_sample()};
        if (snapshot.last_start_rejection != StartRejection::None) {
            std::printf("%s Başlatma reddedildi: %s%s\n", kColorRed, to_string(snapshot.last_start_rejection),
                        kColorReset);
            std::fflush(stdout);
            return;
        }
    }
    // Komutun işlenmesi için bir kontrol adımı beklenir, sonra durum yazılır
    vTaskDelay(pdMS_TO_TICKS(20));
    print_status();
}

void OperatorConsole::print_help() const {
    std::printf("\n%s KOMUTLAR: →/← basılı tut: git, bırak: dur  ↑=hızlan  ↓=yavaşla | boşluk/s=durdur | r=hatayı temizle (araba ortada olmalı) | "
                "h=heartbeat | ?=yardım%s\n",
                kColorBold, kColorReset);
    std::fflush(stdout);
}

void OperatorConsole::print_status() {
    const StateSample snapshot{latest_sample()};
    const ControlOutputs& outputs{snapshot.outputs};
    const PlantState& plant{outputs.plant_state};

    const char* mode_color{kColorGreen};
    const char* mode_text{"ÇALIŞIYOR"};
    if (outputs.mode == ControlMode::Disarmed) {
        mode_color = kColorYellow;
        mode_text = "DURDU";
    } else if (outputs.mode == ControlMode::Faulted) {
        mode_color = kColorRed;
        mode_text = "HATA";
    }

    // Son yazdırmadan beri sayım değiştiyse encoder hareket ediyordur
    const bool is_cart_moving{snapshot.cart_encoder.raw_count != previous_cart_count_};
    const bool is_pendulum_moving{snapshot.pendulum_encoder.raw_count != previous_pendulum_count_};
    previous_cart_count_ = snapshot.cart_encoder.raw_count;
    previous_pendulum_count_ = snapshot.pendulum_encoder.raw_count;

    const EncoderDiagnostics& cart{snapshot.cart_encoder};
    const EncoderDiagnostics& pendulum{snapshot.pendulum_encoder};

    std::printf("\n%s%s DURUM  : %-10s%s hata=%s%s%s güvenlik=%s%s%s | motor=%s hız ayarı=%%%.0f hedef=%+.2f uygulanan=%+.2f%s\n",
                kColorBold, mode_color, mode_text, kColorReset,
                outputs.fault == ControlFault::None ? kColorGreen : kColorRed, to_string(outputs.fault), kColorReset,
                outputs.safety_fault == SafetyFault::None ? kColorGreen : kColorRed, to_string(outputs.safety_fault),
                kColorReset, snapshot.is_motor_enabled ? "AÇIK" : "kapalı",
                static_cast<double>(outputs.speed_setting_ratio * 100.0F), static_cast<double>(outputs.target_duty_ratio), static_cast<double>(snapshot.applied_duty_ratio),
                kColorReset);

    std::printf("%s ARABA  : %s sayım=%-7ld konum=%+7.2f rad  hız=%+7.2f rad/s | pin A=%d B=%d | geçiş A=%lu B=%lu%s\n",
                kColorCyan, is_cart_moving ? "●" : "○", static_cast<long>(cart.raw_count),
                static_cast<double>(plant.cart_shaft_position_radians),
                static_cast<double>(plant.cart_shaft_speed_radians_per_second), cart.pin_levels & 1,
                (cart.pin_levels >> 1) & 1, static_cast<unsigned long>(cart.pin_toggle_counts[0]),
                static_cast<unsigned long>(cart.pin_toggle_counts[1]), kColorReset);

    char angle_text[24]{};
    if (outputs.is_pendulum_angle_known) {
        std::snprintf(angle_text, sizeof(angle_text), "%+7.1f°", static_cast<double>(plant.pendulum_angle_radians * kDegreesPerRadian));
    } else {
        std::snprintf(angle_text, sizeof(angle_text), "bilinmiyor");
    }
    std::printf("%s SARKAÇ : %s sayım=%-7ld açı=%-10s hız=%+7.2f rad/s | pin A=%d B=%d Z=%d | geçiş A=%lu B=%lu Z=%lu | Z darbesi=%lu | Z hata=%ld%s\n",
                kColorMagenta, is_pendulum_moving ? "●" : "○", static_cast<long>(pendulum.raw_count), angle_text,
                static_cast<double>(plant.pendulum_speed_radians_per_second), pendulum.pin_levels & 1,
                (pendulum.pin_levels >> 1) & 1, (pendulum.pin_levels >> 2) & 1,
                static_cast<unsigned long>(pendulum.pin_toggle_counts[0]),
                static_cast<unsigned long>(pendulum.pin_toggle_counts[1]),
                static_cast<unsigned long>(pendulum.pin_toggle_counts[2]),
                static_cast<unsigned long>(pendulum.index_event_count), static_cast<long>(outputs.index_error_counts),
                kColorReset);
    std::printf("%s ● hareket var  ○ hareket yok  | gecikme aşımı=%lu%s\n", kColorDim,
                static_cast<unsigned long>(snapshot.overrun_count), kColorReset);
    std::fflush(stdout);
}

} // namespace pendulum::firmware

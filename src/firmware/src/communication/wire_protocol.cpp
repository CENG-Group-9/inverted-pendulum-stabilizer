#include "communication.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace pendulum::firmware::protocol {

namespace {

constexpr std::size_t kMaxFields{4};
constexpr std::size_t kMaxNumberLength{31};

[[nodiscard]] bool is_space(char character) {
    return character == ' ' || character == '\t' || character == '\r' || character == '\n';
}

[[nodiscard]] std::string_view trim(std::string_view text) {
    while (!text.empty() && is_space(text.front())) {
        text.remove_prefix(1);
    }
    while (!text.empty() && is_space(text.back())) {
        text.remove_suffix(1);
    }
    return text;
}

// Ondalık, işaretsiz tam sayı; taşma ya da başka karakter varsa false
[[nodiscard]] bool parse_id(std::string_view text, std::uint32_t& id) {
    text = trim(text);
    if (text.empty() || text.size() > 10) {
        return false;
    }
    std::uint64_t value{0};
    for (const char character : text) {
        if (character < '0' || character > '9') {
            return false;
        }
        value = value * 10U + static_cast<std::uint64_t>(character - '0');
    }
    if (value > UINT32_MAX) {
        return false;
    }
    id = static_cast<std::uint32_t>(value);
    return true;
}

// Sonlu bir float; NaN, sonsuz ya da artık karakter varsa false
[[nodiscard]] bool parse_float(std::string_view text, float& value) {
    text = trim(text);
    if (text.empty() || text.size() > kMaxNumberLength) {
        return false;
    }
    char buffer[kMaxNumberLength + 1]{};
    std::memcpy(buffer, text.data(), text.size());
    char* end{nullptr};
    const float parsed{std::strtof(buffer, &end)};
    if (end != buffer + text.size() || !std::isfinite(parsed)) {
        return false;
    }
    value = parsed;
    return true;
}

struct KindName {
    std::string_view name;
    WireCommandKind kind;
    // 0: id yok, 1: id zorunlu, 2: id ve değer zorunlu
    int field_count;
};

constexpr KindName kKindNames[]{
    {"heartbeat", WireCommandKind::Heartbeat, 0},
    {"swing_up", WireCommandKind::SwingUp, 1},
    {"hold_upright", WireCommandKind::HoldUpright, 1},
    {"idle", WireCommandKind::Idle, 1},
    {"emergency_stop", WireCommandKind::EmergencyStop, 1},
    {"drive", WireCommandKind::Drive, 2},
    {"set_target", WireCommandKind::SetTarget, 2},
    {"start", WireCommandKind::Start, 0},
    {"stop", WireCommandKind::Stop, 0},
    {"clear", WireCommandKind::ClearFault, 0},
    {"status", WireCommandKind::Status, 0},
    {"help", WireCommandKind::Help, 0},
};

constexpr WireCommand kUnknown{WireCommandKind::Unknown, false, 0, 0.0F};

[[nodiscard]] std::size_t finish(int written, char* buffer, std::size_t buffer_size) {
    if (written < 0 || static_cast<std::size_t>(written) >= buffer_size) {
        if (buffer_size > 0) {
            buffer[0] = '\0';
        }
        return 0;
    }
    return static_cast<std::size_t>(written);
}

[[nodiscard]] CommandPlan single(OperatorCommand command) {
    return CommandPlan{{command, OperatorCommand::None}, 1, ImmediateAck::None, nullptr};
}

[[nodiscard]] CommandPlan immediate(ImmediateAck ack, const char* reason) {
    return CommandPlan{{OperatorCommand::None, OperatorCommand::None}, 0, ack, reason};
}

} // namespace

WireCommand parse_command_line(std::string_view line) {
    line = trim(line);
    if (line.empty() || line.size() > kMaxLineLength) {
        return kUnknown;
    }

    std::string_view fields[kMaxFields]{};
    std::size_t field_count{0};
    while (true) {
        if (field_count == kMaxFields) {
            return kUnknown;
        }
        const std::size_t comma{line.find(',')};
        fields[field_count++] = trim(line.substr(0, comma));
        if (comma == std::string_view::npos) {
            break;
        }
        line.remove_prefix(comma + 1);
    }

    // PC GUI: "C,<n>"
    if (fields[0] == "C" || fields[0] == "c") {
        float selection{0.0F};
        if (field_count != 2 || !parse_float(fields[1], selection)) {
            return kUnknown;
        }
        return WireCommand{WireCommandKind::SelectController, false, 0, selection};
    }

    for (const KindName& entry : kKindNames) {
        if (fields[0] != entry.name) {
            continue;
        }
        WireCommand command{entry.kind, false, 0, 0.0F};
        switch (entry.field_count) {
        case 0:
            // Terminal komutlarına istenirse id eklenebilir: "start,7"
            if (field_count == 1) {
                return command;
            }
            if (field_count == 2 && parse_id(fields[1], command.id)) {
                command.has_id = true;
                return command;
            }
            return kUnknown;
        case 1:
            if (field_count == 2 && parse_id(fields[1], command.id)) {
                command.has_id = true;
                return command;
            }
            return kUnknown;
        default:
            if (field_count == 3 && parse_id(fields[1], command.id) && parse_float(fields[2], command.value)) {
                command.has_id = true;
                return command;
            }
            return kUnknown;
        }
    }
    return kUnknown;
}

CommandPlan plan_command(const WireCommand& command, ControlMode current_mode) {
    switch (command.kind) {
    case WireCommandKind::Heartbeat:
        return single(OperatorCommand::Heartbeat);
    case WireCommandKind::SwingUp:
    case WireCommandKind::HoldUpright:
    case WireCommandKind::Start:
        return single(OperatorCommand::Start);
    case WireCommandKind::Stop:
    case WireCommandKind::EmergencyStop:
        return single(OperatorCommand::Stop);
    case WireCommandKind::ClearFault:
        return single(OperatorCommand::ClearFault);
    case WireCommandKind::Idle:
        // Mobil uygulama hatayı "idle" ile temizler; hata yoksa durdurur
        return single(current_mode == ControlMode::Faulted ? OperatorCommand::ClearFault : OperatorCommand::Stop);
    case WireCommandKind::Drive: {
        if (current_mode == ControlMode::Faulted) {
            return immediate(ImmediateAck::Reject, "faulted");
        }
        // Hız sıfırsa yeni yön komutu gönderilmez; JogController tutma süresi dolunca durur
        if (command.value == 0.0F) {
            return immediate(ImmediateAck::Accept, nullptr);
        }
        const OperatorCommand direction{command.value > 0.0F ? OperatorCommand::JogRight : OperatorCommand::JogLeft};
        // Çalışmıyorsa önce başlatılır (terminaldeki ok tuşlarıyla aynı davranış)
        if (current_mode == ControlMode::Disarmed) {
            return CommandPlan{{OperatorCommand::Start, direction}, 2, ImmediateAck::None, nullptr};
        }
        return single(direction);
    }
    case WireCommandKind::SetTarget:
        return immediate(ImmediateAck::Reject, "unsupported");
    case WireCommandKind::SelectController:
    case WireCommandKind::Status:
    case WireCommandKind::Help:
    case WireCommandKind::Unknown:
        break;
    }
    return immediate(ImmediateAck::None, nullptr);
}

AckResult evaluate_ack(const HandledCommand& handled_command) {
    const ControlMode mode{handled_command.mode_after};
    switch (handled_command.request.command) {
    case OperatorCommand::Start:
        if (handled_command.start_rejection != StartRejection::None) {
            return AckResult{false, wire_start_rejection_name(handled_command.start_rejection)};
        }
        if (mode == ControlMode::Faulted) {
            return AckResult{false, "faulted"};
        }
        return mode == ControlMode::Running ? AckResult{true, nullptr} : AckResult{false, "not_started"};
    case OperatorCommand::ClearFault:
        return mode == ControlMode::Faulted ? AckResult{false, "fault_active"} : AckResult{true, nullptr};
    case OperatorCommand::JogRight:
    case OperatorCommand::JogLeft:
    case OperatorCommand::SpeedUp:
    case OperatorCommand::SpeedDown:
        return mode == ControlMode::Running ? AckResult{true, nullptr} : AckResult{false, "not_running"};
    case OperatorCommand::Stop:
    case OperatorCommand::Heartbeat:
    case OperatorCommand::None:
        break;
    }
    return AckResult{true, nullptr};
}

const char* wire_mode_name(ControlMode mode, bool is_balance_profile) {
    switch (mode) {
    case ControlMode::Disarmed:
        return "idle";
    case ControlMode::Running:
        return is_balance_profile ? "stabilize" : "drive";
    case ControlMode::Faulted:
        return "fault";
    }
    return "fault";
}

const char* wire_fault_name(ControlFault fault, SafetyFault safety_fault) {
    switch (fault) {
    case ControlFault::None:
        return "none";
    case ControlFault::PendulumFell:
        return "pendulum_fell";
    case ControlFault::LoopOverrun:
        return "loop_overrun";
    case ControlFault::SensorFailure:
        return "sensor_failure";
    case ControlFault::Safety:
        break;
    }
    switch (safety_fault) {
    case SafetyFault::InvalidMeasurement:
        return "invalid_measurement";
    case SafetyFault::PositionLimit:
        return "position_limit";
    case SafetyFault::Overspeed:
        return "overspeed";
    case SafetyFault::StallOrEncoderFailure:
        return "stall";
    case SafetyFault::CommandTimeout:
        return "command_timeout";
    case SafetyFault::EncoderCountLoss:
        return "encoder_count_loss";
    case SafetyFault::None:
        break;
    }
    return "safety";
}

const char* wire_start_rejection_name(StartRejection rejection) {
    switch (rejection) {
    case StartRejection::None:
        return "none";
    case StartRejection::SensorsNotCalibrated:
        return "sensors_not_calibrated";
    case StartRejection::AngleUnknown:
        return "angle_unknown";
    case StartRejection::OutsideStartWindow:
        return "outside_start_window";
    }
    return "rejected";
}

std::size_t format_telemetry_line(const PlantState& state, float pulley_radius_meters, char* buffer,
                                  std::size_t buffer_size) {
    // Mil dönüşü (rad) × makara yarıçapı (m) = arabanın yolu (m)
    const float values[4]{state.cart_shaft_position_radians * pulley_radius_meters,
                          state.cart_shaft_speed_radians_per_second * pulley_radius_meters,
                          state.pendulum_angle_radians, state.pendulum_speed_radians_per_second};
    for (const float value : values) {
        // Alıcılar NaN içeren satırı tamamen atar; bozuk örnek hiç gönderilmez
        if (!std::isfinite(value)) {
            return finish(-1, buffer, buffer_size);
        }
    }
    return finish(std::snprintf(buffer, buffer_size, "%.4f,%.4f,%.4f,%.4f\n", static_cast<double>(values[0]),
                                static_cast<double>(values[1]), static_cast<double>(values[2]),
                                static_cast<double>(values[3])),
                  buffer, buffer_size);
}

std::size_t format_ack_line(std::uint32_t id, const AckResult& result, char* buffer, std::size_t buffer_size) {
    if (result.is_accepted) {
        return finish(std::snprintf(buffer, buffer_size, "ack,%lu,1\n", static_cast<unsigned long>(id)), buffer,
                      buffer_size);
    }
    return finish(std::snprintf(buffer, buffer_size, "ack,%lu,0,%s\n", static_cast<unsigned long>(id),
                                result.reason != nullptr ? result.reason : "rejected"),
                  buffer, buffer_size);
}

std::size_t format_mode_line(ControlMode mode, bool is_balance_profile, char* buffer, std::size_t buffer_size) {
    return finish(std::snprintf(buffer, buffer_size, "mode,%s\n", wire_mode_name(mode, is_balance_profile)), buffer,
                  buffer_size);
}

std::size_t format_fault_line(ControlFault fault, SafetyFault safety_fault, char* buffer, std::size_t buffer_size) {
    return finish(std::snprintf(buffer, buffer_size, "fault,%s\n", wire_fault_name(fault, safety_fault)), buffer,
                  buffer_size);
}

} // namespace pendulum::firmware::protocol

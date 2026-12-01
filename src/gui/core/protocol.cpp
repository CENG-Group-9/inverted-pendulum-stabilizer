#include "core/protocol.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <numbers>

namespace pendulum::gui {
namespace {
constexpr std::size_t kValueBufferSize = 64;

// Formats with 4 decimals; a negative zero result becomes "0.0000".
std::string format_wire_value(double value) {
    std::array<char, kValueBufferSize> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "%.4f", value);
    std::string text{buffer.data()};
    if (text == "-0.0000") {
        return "0.0000";
    }
    return text;
}
} // namespace

std::string_view wire_name(PendulumMode mode) {
    switch (mode) {
    case PendulumMode::Idle:
        return "idle";
    case PendulumMode::SwingUp:
        return "swing_up";
    case PendulumMode::Stabilize:
        return "stabilize";
    case PendulumMode::EmergencyStop:
        return "emergency_stop";
    case PendulumMode::Fault:
        return "fault";
    }
    return "idle";
}

std::string_view wire_name(ControllerKind controller) {
    switch (controller) {
    case ControllerKind::Lqr:
        return "lqr";
    case ControllerKind::Rl:
        return "rl";
    case ControllerKind::Manual:
        return "manual";
    }
    return "lqr";
}

std::string_view wire_name(CommandKind kind) {
    switch (kind) {
    case CommandKind::SwingUp:
        return "swing_up";
    case CommandKind::HoldUpright:
        return "hold_upright";
    case CommandKind::Idle:
        return "idle";
    case CommandKind::EmergencyStop:
        return "emergency_stop";
    case CommandKind::SetTarget:
        return "set_target";
    case CommandKind::Drive:
        return "drive";
    case CommandKind::SetController:
        return "set_controller";
    }
    return "idle";
}

std::optional<PendulumMode> mode_from_wire_name(std::string_view name) {
    constexpr std::array<PendulumMode, 5> kAllModes{PendulumMode::Idle, PendulumMode::SwingUp,
                                                    PendulumMode::Stabilize,
                                                    PendulumMode::EmergencyStop,
                                                    PendulumMode::Fault};
    for (const PendulumMode mode : kAllModes) {
        if (wire_name(mode) == name) {
            return mode;
        }
    }
    return std::nullopt;
}

double wrap_radians(double angle_radians) {
    constexpr double kFullTurnRadians = 2.0 * std::numbers::pi;
    double wrapped_radians = std::fmod(angle_radians, kFullTurnRadians);
    if (wrapped_radians < 0.0) {
        wrapped_radians += kFullTurnRadians;
    }
    if (wrapped_radians > std::numbers::pi) {
        wrapped_radians -= kFullTurnRadians;
    }
    return wrapped_radians;
}

std::string Command::encode() const {
    std::string line{wire_name(kind)};
    line += ',';
    line += std::to_string(id);
    switch (kind) {
    case CommandKind::SetTarget:
        line += ',' + format_wire_value(target_cart_position_meters);
        break;
    case CommandKind::Drive:
        line += ',' + format_wire_value(drive_velocity_meters_per_second);
        break;
    case CommandKind::SetController:
        line += ',';
        line += wire_name(controller);
        break;
    default:
        break;
    }
    line += '\n';
    return line;
}
} // namespace pendulum::gui

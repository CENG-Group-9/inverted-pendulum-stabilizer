#pragma once
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>

// Wire format shared with the ESP32 firmware and the mobile app (protocol v3).
// Every message is one text line ending in '\n', fields separated by commas, SI units.
namespace pendulum::gui {

// The integer value is the method number on the wire.
enum class ControllerMode : int { Rl = 0, Lqr = 1 };

// The integer value is the state number on the wire.
enum class DeviceState : int { Idle = 0, SwingUp = 1, Balancing = 2, Fault = 3 };

struct SystemStatus {
    double cart_position_meters{0.0}; // 0 is the rail centre, positive to the right
    double cart_velocity_meters_per_second{0.0};
    double rod_angle_radians{0.0}; // 0 is upright
    double rod_angular_velocity_radians_per_second{0.0};
    double target_position_meters{0.0}; // where the device is steering the cart now
    ControllerMode controller_mode{ControllerMode::Lqr};
    DeviceState device_state{DeviceState::Idle};
    double cart_acceleration_meters_per_second_squared{0.0};
    double time_seconds{0.0}; // arrival time; the device sends no timestamp
};

inline constexpr std::string_view kStartCommand = "S\n";
inline constexpr std::string_view kResetCommand = "R\n";

[[nodiscard]] inline std::string make_controller_command(ControllerMode mode) {
    return "C," + std::to_string(static_cast<int>(mode)) + "\n";
}

[[nodiscard]] inline const char* controller_mode_name(ControllerMode mode) {
    return mode == ControllerMode::Rl ? "RL" : "LQR";
}

[[nodiscard]] inline const char* device_state_name(DeviceState state) {
    switch (state) {
    case DeviceState::Idle:
        return "Idle";
    case DeviceState::SwingUp:
        return "Swing-up";
    case DeviceState::Balancing:
        return "Balancing";
    case DeviceState::Fault:
        return "Fault";
    }
    return "?";
}

namespace detail {
[[nodiscard]] inline std::optional<double> parse_number(std::string_view token) {
    double value = 0.0;
    const auto [parse_end, parse_error] =
        std::from_chars(token.data(), token.data() + token.size(), value);
    if (token.empty() || parse_error != std::errc{} || parse_end != token.data() + token.size() ||
        !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

[[nodiscard]] inline std::optional<int> parse_code(std::string_view token, int largest_code) {
    int value = 0;
    const auto [parse_end, parse_error] =
        std::from_chars(token.data(), token.data() + token.size(), value);
    if (token.empty() || parse_error != std::errc{} || parse_end != token.data() + token.size() ||
        value < 0 || value > largest_code) {
        return std::nullopt;
    }
    return value;
}
} // namespace detail

inline constexpr std::size_t kTelemetryFieldCount = 7;

// One telemetry line: x, x_dot, theta, theta_dot, target, method, state.
// Returns nullopt for a wrong field count, a non-number, NaN or infinity, or an unknown code.
[[nodiscard]] inline std::optional<SystemStatus> parse_telemetry_line(std::string_view line) {
    std::array<std::string_view, kTelemetryFieldCount> tokens{};
    std::size_t cursor = 0;
    for (std::size_t field_index = 0; field_index < tokens.size(); ++field_index) {
        const std::size_t comma_position = line.find(',', cursor);
        const bool is_last_field = field_index + 1 == tokens.size();
        if (is_last_field != (comma_position == std::string_view::npos)) {
            return std::nullopt; // too few or too many fields
        }
        const std::size_t token_end = is_last_field ? line.size() : comma_position;
        tokens[field_index] = line.substr(cursor, token_end - cursor);
        cursor = token_end + 1;
    }

    SystemStatus status{};
    const std::array<double*, 5> number_fields{
        &status.cart_position_meters,
        &status.cart_velocity_meters_per_second,
        &status.rod_angle_radians,
        &status.rod_angular_velocity_radians_per_second,
        &status.target_position_meters,
    };
    for (std::size_t field_index = 0; field_index < number_fields.size(); ++field_index) {
        const std::optional<double> value = detail::parse_number(tokens[field_index]);
        if (!value) {
            return std::nullopt;
        }
        *number_fields[field_index] = *value;
    }

    const std::optional<int> method = detail::parse_code(tokens[5], 1);
    const std::optional<int> state = detail::parse_code(tokens[6], 3);
    if (!method || !state) {
        return std::nullopt;
    }
    status.controller_mode = static_cast<ControllerMode>(*method);
    status.device_state = static_cast<DeviceState>(*state);
    status.rod_angle_radians = std::remainder(status.rod_angle_radians, 2.0 * std::numbers::pi);
    return status;
}
} // namespace pendulum::gui

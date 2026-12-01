#include "core/command_parser.h"

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <system_error>
#include <vector>

namespace pendulum::gui {
namespace {
constexpr std::size_t kPlainFieldCount = 2;
constexpr std::size_t kValueFieldCount = 3;
constexpr std::size_t kIdFieldIndex = 1;
constexpr std::size_t kValueFieldIndex = 2;

bool is_space(char character) {
    return character == ' ' || character == '\t' || character == '\r' || character == '\n';
}

std::string_view trim(std::string_view text) {
    while (!text.empty() && is_space(text.front())) {
        text.remove_prefix(1);
    }
    while (!text.empty() && is_space(text.back())) {
        text.remove_suffix(1);
    }
    return text;
}

std::vector<std::string_view> split_fields(std::string_view text) {
    std::vector<std::string_view> fields;
    std::size_t cursor{0};
    while (true) {
        const std::size_t comma_position = text.find(',', cursor);
        if (comma_position == std::string_view::npos) {
            fields.push_back(text.substr(cursor));
            return fields;
        }
        fields.push_back(text.substr(cursor, comma_position - cursor));
        cursor = comma_position + 1;
    }
}

std::optional<int> parse_id(std::string_view field) {
    field = trim(field);
    int value{0};
    const auto [parse_end, parse_error] =
        std::from_chars(field.data(), field.data() + field.size(), value);
    if (field.empty() || parse_error != std::errc{} || parse_end != field.data() + field.size()) {
        return std::nullopt;
    }
    return value;
}

std::optional<double> parse_finite_number(std::string_view field) {
    field = trim(field);
    if (field.size() > 1 && field.front() == '+' && field[1] != '-') {
        field.remove_prefix(1);
    }
    double value{0.0};
    const auto [parse_end, parse_error] =
        std::from_chars(field.data(), field.data() + field.size(), value);
    if (field.empty() || parse_error != std::errc{} || parse_end != field.data() + field.size() ||
        !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

std::optional<CommandKind> command_kind_from_wire_name(std::string_view name) {
    constexpr std::array<CommandKind, 7> kAllKinds{
        CommandKind::SwingUp, CommandKind::HoldUpright,   CommandKind::Idle,
        CommandKind::EmergencyStop, CommandKind::SetTarget, CommandKind::Drive,
        CommandKind::SetController};
    for (const CommandKind kind : kAllKinds) {
        if (wire_name(kind) == name) {
            return kind;
        }
    }
    return std::nullopt;
}

std::optional<ControllerKind> controller_from_wire_name(std::string_view name) {
    constexpr std::array<ControllerKind, 3> kAllControllers{ControllerKind::Lqr, ControllerKind::Rl,
                                                            ControllerKind::Manual};
    for (const ControllerKind controller : kAllControllers) {
        if (wire_name(controller) == name) {
            return controller;
        }
    }
    return std::nullopt;
}
} // namespace

bool is_heartbeat_line(std::string_view line) {
    return trim(line) == trim(kHeartbeatLine);
}

std::optional<Command> parse_command_line(std::string_view line) {
    const std::vector<std::string_view> fields = split_fields(trim(line));
    if (fields.size() < kPlainFieldCount) {
        return std::nullopt;
    }
    const std::optional<CommandKind> kind = command_kind_from_wire_name(trim(fields[0]));
    const std::optional<int> id = parse_id(fields[kIdFieldIndex]);
    if (!kind || !id) {
        return std::nullopt;
    }
    Command command{.id = *id, .kind = *kind};
    const bool has_value =
        *kind == CommandKind::SetTarget || *kind == CommandKind::Drive ||
        *kind == CommandKind::SetController;
    if (fields.size() != (has_value ? kValueFieldCount : kPlainFieldCount)) {
        return std::nullopt;
    }
    if (*kind == CommandKind::SetController) {
        const std::optional<ControllerKind> controller =
            controller_from_wire_name(trim(fields[kValueFieldIndex]));
        if (!controller) {
            return std::nullopt;
        }
        command.controller = *controller;
    } else if (has_value) {
        const std::optional<double> value = parse_finite_number(fields[kValueFieldIndex]);
        if (!value) {
            return std::nullopt;
        }
        if (*kind == CommandKind::SetTarget) {
            command.target_cart_position_meters = *value;
        } else {
            command.drive_velocity_meters_per_second = *value;
        }
    }
    return command;
}
} // namespace pendulum::gui

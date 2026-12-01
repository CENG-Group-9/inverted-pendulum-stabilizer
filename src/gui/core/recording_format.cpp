#include "core/recording_format.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <system_error>
#include <vector>

namespace pendulum::gui {
namespace {
constexpr std::string_view kVersionField = "version=1";
constexpr std::string_view kSourceField = "source=";
constexpr std::string_view kMagic = "#pendulum_recording,";
constexpr std::string_view kColumnsLine =
    "kind,time_seconds,cart_position_m,cart_velocity_mps,rod_angle_rad,rod_velocity_radps,id,name,"
    "value,detail";
constexpr std::size_t kColumnCount = 10;
constexpr std::size_t kNumberBufferSize = 48;
constexpr std::string_view kAcceptedName = "accepted";
constexpr std::string_view kRejectedName = "rejected";
constexpr std::string_view kUnknownFaultName = "unknown";

enum Column : std::size_t {
    KindColumn,
    TimeColumn,
    PositionColumn,
    VelocityColumn,
    AngleColumn,
    AngularVelocityColumn,
    IdColumn,
    NameColumn,
    ValueColumn,
    DetailColumn
};

std::string format_number(const char* format, double value) {
    std::array<char, kNumberBufferSize> buffer{};
    std::snprintf(buffer.data(), buffer.size(), format, value);
    return buffer.data();
}

std::string clean_text(std::string_view text) {
    std::string cleaned{text};
    std::ranges::replace_if(
        cleaned,
        [](char letter) {
            return letter == ',' || letter == '"' || letter == '#' || letter == '\r' ||
                   letter == '\n';
        },
        ' ');
    return cleaned;
}

std::string_view without_line_end(std::string_view line) {
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
        line.remove_suffix(1);
    }
    return line;
}

std::optional<double> parse_number(std::string_view text) {
    if (text.empty()) {
        return std::nullopt;
    }
    const std::string owned{text};
    char* end = nullptr;
    const double value = std::strtod(owned.c_str(), &end);
    if (end != owned.c_str() + owned.size() || !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

std::optional<int> parse_id(std::string_view text) {
    int value{0};
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (text.empty() || result.ec != std::errc{} || result.ptr != text.data() + text.size()) {
        return std::nullopt;
    }
    return value;
}

std::vector<std::string_view> split_cells(std::string_view line) {
    std::vector<std::string_view> cells;
    std::size_t start{0};
    while (true) {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string_view::npos) {
            cells.push_back(line.substr(start));
            return cells;
        }
        cells.push_back(line.substr(start, comma - start));
        start = comma + 1;
    }
}

std::string event_row_text(std::string_view kind, double time_seconds, std::string_view id,
                           std::string_view name, std::string_view value,
                           std::string_view detail) {
    std::string row{kind};
    row += ',' + format_number("%.6f", time_seconds) + ",,,,," + std::string{id} + ',' +
           std::string{name} + ',' + std::string{value} + ',' + std::string{detail} + '\n';
    return row;
}

std::optional<CommandKind> command_kind_from_wire_name(std::string_view name) {
    constexpr std::array<CommandKind, 7> kAllKinds{
        CommandKind::SwingUp,       CommandKind::HoldUpright, CommandKind::Idle,
        CommandKind::EmergencyStop, CommandKind::SetTarget,   CommandKind::Drive,
        CommandKind::SetController};
    for (const CommandKind kind : kAllKinds) {
        if (wire_name(kind) == name) {
            return kind;
        }
    }
    return std::nullopt;
}

std::optional<ControllerKind> controller_from_wire_name(std::string_view name) {
    for (const ControllerKind controller :
         {ControllerKind::Lqr, ControllerKind::Rl, ControllerKind::Manual}) {
        if (wire_name(controller) == name) {
            return controller;
        }
    }
    return std::nullopt;
}

std::optional<RecordingRow> parse_command_row(double time_seconds,
                                              const std::vector<std::string_view>& cells) {
    const std::optional<CommandKind> kind = command_kind_from_wire_name(cells[NameColumn]);
    const std::optional<int> id = parse_id(cells[IdColumn]);
    if (!kind || !id) {
        return std::nullopt;
    }
    Command command{.id = *id, .kind = *kind};
    if (*kind == CommandKind::SetTarget || *kind == CommandKind::Drive) {
        const std::optional<double> value = parse_number(cells[ValueColumn]);
        if (!value) {
            return std::nullopt;
        }
        if (*kind == CommandKind::SetTarget) {
            command.target_cart_position_meters = *value;
        } else {
            command.drive_velocity_meters_per_second = *value;
        }
    } else if (*kind == CommandKind::SetController) {
        const std::optional<ControllerKind> controller =
            controller_from_wire_name(cells[DetailColumn]);
        if (!controller) {
            return std::nullopt;
        }
        command.controller = *controller;
    }
    return SessionEvent{time_seconds, command};
}
} // namespace

std::string recording_header_text(std::string_view source) {
    const std::string cleaned_source = source.empty() ? std::string{"unknown"} : clean_text(source);
    return std::string{kMagic} + std::string{kVersionField} + ',' + std::string{kSourceField} +
           cleaned_source + '\n' + std::string{kColumnsLine} + '\n';
}

std::string recording_header_source(std::string_view version_line) {
    version_line = without_line_end(version_line);
    const std::size_t position = version_line.find(kSourceField);
    if (!version_line.starts_with(kMagic) || position == std::string_view::npos) {
        return "unknown";
    }
    std::string_view source = version_line.substr(position + kSourceField.size());
    source = source.substr(0, source.find(','));
    return source.empty() ? std::string{"unknown"} : std::string{source};
}

RecordingHeaderStatus check_recording_header(std::string_view version_line,
                                             std::string_view columns_line) {
    version_line = without_line_end(version_line);
    columns_line = without_line_end(columns_line);
    if (!version_line.starts_with(kMagic)) {
        return RecordingHeaderStatus::NotARecording;
    }
    // The first field after the magic is the version; extra fields (source=...) are allowed.
    std::string_view fields = version_line.substr(kMagic.size());
    fields = fields.substr(0, fields.find(','));
    if (fields != kVersionField) {
        return RecordingHeaderStatus::UnsupportedVersion;
    }
    return columns_line == kColumnsLine ? RecordingHeaderStatus::Valid
                                        : RecordingHeaderStatus::WrongColumns;
}

std::string encode_telemetry_row(const Telemetry& telemetry) {
    std::string row{"telemetry,"};
    row += format_number("%.6f", telemetry.time_seconds) + ',' +
           format_number("%.9g", telemetry.cart_position_meters) + ',' +
           format_number("%.9g", telemetry.cart_velocity_meters_per_second) + ',' +
           format_number("%.9g", telemetry.rod_angle_radians) + ',' +
           format_number("%.9g", telemetry.rod_angular_velocity_radians_per_second) + ",,,,\n";
    return row;
}

std::string encode_event_row(const SessionEvent& event) {
    if (const auto* command = std::get_if<Command>(&event.payload)) {
        std::string value;
        std::string detail;
        if (command->kind == CommandKind::SetTarget) {
            value = format_number("%.9g", command->target_cart_position_meters);
        } else if (command->kind == CommandKind::Drive) {
            value = format_number("%.9g", command->drive_velocity_meters_per_second);
        } else if (command->kind == CommandKind::SetController) {
            detail = std::string{wire_name(command->controller)};
        }
        return event_row_text("command", event.time_seconds, std::to_string(command->id),
                              wire_name(command->kind), value, detail);
    }
    if (const auto* ack = std::get_if<Ack>(&event.payload)) {
        return event_row_text("ack", event.time_seconds, std::to_string(ack->id),
                              ack->is_accepted ? kAcceptedName : kRejectedName, "",
                              clean_text(ack->reason));
    }
    if (const auto* mode_line = std::get_if<ModeLine>(&event.payload)) {
        return event_row_text("mode", event.time_seconds, "", wire_name(mode_line->mode), "", "");
    }
    const auto& fault_line = std::get<FaultLine>(event.payload);
    const std::string name = clean_text(fault_line.name);
    return event_row_text("fault", event.time_seconds, "", name.empty() ? kUnknownFaultName : name,
                          "", "");
}

std::optional<RecordingRow> parse_recording_row(std::string_view line) {
    const std::vector<std::string_view> cells = split_cells(without_line_end(line));
    if (cells.size() != kColumnCount) {
        return std::nullopt;
    }
    const std::optional<double> time_seconds = parse_number(cells[TimeColumn]);
    if (!time_seconds) {
        return std::nullopt;
    }
    const std::string_view kind = cells[KindColumn];
    if (kind == "telemetry") {
        const std::optional<double> position = parse_number(cells[PositionColumn]);
        const std::optional<double> velocity = parse_number(cells[VelocityColumn]);
        const std::optional<double> angle = parse_number(cells[AngleColumn]);
        const std::optional<double> angular_velocity = parse_number(cells[AngularVelocityColumn]);
        if (!position || !velocity || !angle || !angular_velocity) {
            return std::nullopt;
        }
        return Telemetry{*position, *velocity, *angle, *angular_velocity, *time_seconds};
    }
    const std::string_view name = cells[NameColumn];
    if (kind == "command") {
        return parse_command_row(*time_seconds, cells);
    }
    if (kind == "ack") {
        const std::optional<int> id = parse_id(cells[IdColumn]);
        if (!id || (name != kAcceptedName && name != kRejectedName)) {
            return std::nullopt;
        }
        return SessionEvent{*time_seconds,
                            Ack{*id, name == kAcceptedName, std::string{cells[DetailColumn]}}};
    }
    if (kind == "mode") {
        const std::optional<PendulumMode> mode = mode_from_wire_name(name);
        if (!mode) {
            return std::nullopt;
        }
        return SessionEvent{*time_seconds, ModeLine{*mode}};
    }
    if (kind == "fault" && !name.empty()) {
        return SessionEvent{*time_seconds, FaultLine{std::string{name}}};
    }
    return std::nullopt;
}
} // namespace pendulum::gui

#pragma once
#include <optional>
#include <string>
#include <string_view>
#include <variant>

#include "core/protocol.h"

namespace pendulum::gui {
struct ModeLine {
    PendulumMode mode{PendulumMode::Idle};
};

struct FaultLine {
    std::string name;
};

using DeviceLine = std::variant<Telemetry, Ack, ModeLine, FaultLine>;

// Decodes one device line without its newline; unknown tags and bad lines give nullopt.
[[nodiscard]] std::optional<DeviceLine> parse_device_line(std::string_view line);
} // namespace pendulum::gui

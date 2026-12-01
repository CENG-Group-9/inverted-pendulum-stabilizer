#pragma once
#include <optional>
#include <string_view>

#include "core/protocol.h"

namespace pendulum::gui {
// Decodes one command line without its newline, as a device would; malformed lines give nullopt.
[[nodiscard]] std::optional<Command> parse_command_line(std::string_view line);

// True for the PC's keep-alive line (with or without its newline).
[[nodiscard]] bool is_heartbeat_line(std::string_view line);
} // namespace pendulum::gui

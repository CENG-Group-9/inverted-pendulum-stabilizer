#pragma once
#include <string>
#include <variant>
#include <vector>

#include "core/device_line.h"
#include "core/protocol.h"

namespace pendulum::gui {
// Where a session's data came from: the built-in simulator, a serial port, or an old file.
inline constexpr const char* kSimulationSource = "simulation";
inline constexpr const char* kUnknownSource = "unknown";
inline constexpr const char* kSerialSourcePrefix = "serial:";

// Fault name used for the event that marks the link closing.
inline constexpr const char* kLinkClosedFaultName = "link_closed";

// A sent command, a received ack, a mode change or a fault (a closed link counts as a fault).
using SessionEventPayload = std::variant<Command, Ack, ModeLine, FaultLine>;

struct SessionEvent {
    double time_seconds{0.0};
    SessionEventPayload payload;
};

// Everything one session produced, both lists in time order.
struct SessionData {
    std::vector<Telemetry> samples;
    std::vector<SessionEvent> events;
    std::string source{kUnknownSource};
};
} // namespace pendulum::gui

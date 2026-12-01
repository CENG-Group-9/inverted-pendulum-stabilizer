#pragma once
// Recording CSV, format version 1 (pandas: pd.read_csv(path, comment="#"); Excel opens it as is).
//   Line 1:  #pendulum_recording,version=1,source=<simulation | serial:<port> | unknown>
//            (older files have no source field and count as unknown)
//   Line 2:  kind,time_seconds,cart_position_m,cart_velocity_mps,rod_angle_rad,rod_velocity_radps,id,name,value,detail
//   Then one row per record; time_seconds counts from the start of the recording; unused cells are empty.
//   telemetry  time + the four state columns (SI units, angle 0 = upright, + toward +x)
//   command    id, name = wire name (swing_up, hold_upright, idle, emergency_stop, set_target,
//              drive, set_controller), value = target meters or drive m/s, detail = controller
//   ack        id (0 = state noted when the recording began), name = accepted | rejected, detail = reason
//   mode       name = idle | swing_up | stabilize | emergency_stop | fault
//   fault      name = fault name; "link_closed" marks the port closing
// Text cells never contain ',', '"', '#' or line breaks (replaced by spaces).
#include <optional>
#include <string>
#include <string_view>
#include <variant>

#include "core/protocol.h"
#include "core/session_data.h"

namespace pendulum::gui {
inline constexpr int kRecordingFormatVersion = 1;

enum class RecordingHeaderStatus { Valid, NotARecording, UnsupportedVersion, WrongColumns };

using RecordingRow = std::variant<Telemetry, SessionEvent>;

// The two header lines, each ending in a newline; source is "simulation" or "serial:<port>".
[[nodiscard]] std::string recording_header_text(std::string_view source = "unknown");
// The source named in the first header line; "unknown" when it has none.
[[nodiscard]] std::string recording_header_source(std::string_view version_line);
[[nodiscard]] RecordingHeaderStatus check_recording_header(std::string_view version_line,
                                                           std::string_view columns_line);

// One row ending in a newline; the telemetry's own time_seconds is written as it is.
[[nodiscard]] std::string encode_telemetry_row(const Telemetry& telemetry);
[[nodiscard]] std::string encode_event_row(const SessionEvent& event);

// Decodes one row without its newline; nullopt when it is malformed.
[[nodiscard]] std::optional<RecordingRow> parse_recording_row(std::string_view line);
} // namespace pendulum::gui

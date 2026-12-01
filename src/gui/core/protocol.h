#pragma once
#include <optional>
#include <string>
#include <string_view>

namespace pendulum::gui {
// Physical and protocol limits; keep in sync with the mobile app's physical_constants.dart.
inline constexpr double kRodLengthMeters = 0.33;
inline constexpr double kRailHalfTravelMeters = 0.42;
inline constexpr double kTargetLimitFraction = 0.9;
inline constexpr double kTargetLimitMeters = kTargetLimitFraction * kRailHalfTravelMeters;
inline constexpr double kDriveMaximumSpeedMetersPerSecond = 0.3;

// One sample in SI units; time_seconds is the PC arrival time, the device sends no timestamp.
struct Telemetry {
    double cart_position_meters{0.0}; // along the rail, +x is right
    double cart_velocity_meters_per_second{0.0};
    double rod_angle_radians{0.0}; // 0 is upright, wrapped to (-pi, pi], positive tips toward +x
    double rod_angular_velocity_radians_per_second{0.0};
    double time_seconds{0.0};
};

enum class PendulumMode { Idle, SwingUp, Stabilize, EmergencyStop, Fault };

enum class ControllerKind { Lqr, Rl, Manual };

struct Ack {
    int id{0};
    bool is_accepted{false};
    std::string reason; // empty when the device gave none
};

enum class CommandKind {
    SwingUp,
    HoldUpright,
    Idle,
    EmergencyStop,
    SetTarget,
    Drive,
    SetController, // PROVISIONAL PC-only extension, not yet in the team protocol doc
};

struct Command {
    int id{0};
    CommandKind kind{CommandKind::Idle};
    double target_cart_position_meters{0.0}; // used by SetTarget
    double drive_velocity_meters_per_second{0.0}; // used by Drive
    ControllerKind controller{ControllerKind::Lqr}; // used by SetController

    // One wire line ending in a newline; values with 4 decimals, never "-0.0000".
    [[nodiscard]] std::string encode() const;
};

inline constexpr std::string_view kHeartbeatLine = "heartbeat\n";

[[nodiscard]] std::string_view wire_name(PendulumMode mode);
[[nodiscard]] std::string_view wire_name(ControllerKind controller);
[[nodiscard]] std::string_view wire_name(CommandKind kind);
[[nodiscard]] std::optional<PendulumMode> mode_from_wire_name(std::string_view name);

// Wraps an angle to (-pi, pi].
[[nodiscard]] double wrap_radians(double angle_radians);
} // namespace pendulum::gui

#pragma once

#include <string>
#include <vector>

extern "C" {
#include "lqr_controller.h"
#include "pendulum_state_estimator.h"
}

namespace pendulum::firmware {

// Modes of the wire protocol (`mode,<name>`)
enum class RigMode {
    kIdle,
    kSwingUp,
    kStabilize,
    kEmergencyStop,
    kFault,
};

[[nodiscard]] const char* rig_mode_wire_name(RigMode mode);

// What the motor driver should do in this control period
struct MotorCommand {
    // false: driver off, the cart coasts. true with duty 0: both low sides on, the motor brakes.
    bool is_driver_enabled;
    // -1.0 full push toward -x, +1.0 full push toward +x
    float duty_ratio;
};

struct LimitSwitchState {
    bool is_left_pressed;
    bool is_right_pressed;
};

// Modes, commands and safety of the rig. Hardware free: the caller feeds the measured state
// every control period and sends the returned lines. Not thread safe; the caller locks.
class RigSupervisor final {
public:
    // With balance modes off, swing_up and hold_upright are rejected (controller not tuned yet)
    explicit RigSupervisor(bool are_balance_modes_enabled);

    // One control period (RIG_CONTROL_PERIOD_SECONDS). On telemetry periods (50 Hz) the lines to
    // broadcast are appended to `broadcast_lines`, one wire line per entry, without newline.
    MotorCommand step(const PendulumState& measured_state, const LimitSwitchState& limit_switches,
                      std::vector<std::string>& broadcast_lines);

    // A WebSocket client finished its handshake: the heartbeat watchdog starts
    void on_client_connected();

    // One received line; returns the reply for the sender (`ack,...`) or an empty string
    [[nodiscard]] std::string handle_line(const std::string& line);

private:
    enum class MotionSource {
        kNone,
        kDrive,
        kJog,
    };

    // Returns an empty string when accepted, otherwise the reject reason
    std::string apply_command(const std::string& kind, bool has_value, float value);
    void check_heartbeat();
    void on_link_lost();
    void release_motion();
    void raise_fault(const char* name, bool should_change_mode);
    void begin_swing_up();
    void enter_stabilize(float target_meters, float ramped_target_meters);
    void check_limits(const LimitSwitchState& limit_switches);

    [[nodiscard]] MotorCommand idle_command();
    [[nodiscard]] MotorCommand stabilize_command();
    [[nodiscard]] MotorCommand swing_up_command();
    [[nodiscard]] float velocity_loop_duty(float reference_velocity) const;
    [[nodiscard]] MotorCommand guard_rail_ends(MotorCommand command,
                                               const LimitSwitchState& limit_switches) const;
    void append_mode_lines(std::vector<std::string>& lines) const;

    bool are_balance_modes_enabled_;
    double time_seconds_{0.0};
    unsigned step_count_{0};
    PendulumState state_{};

    RigMode mode_{RigMode::kIdle};
    std::string fault_;
    std::vector<std::string> pending_events_;

    // Heartbeat watchdog
    bool is_heartbeat_armed_{false};
    bool is_link_lost_reported_{false};
    double last_heartbeat_seconds_{0.0};

    // Mode line cadence
    RigMode last_sent_mode_{RigMode::kIdle};
    double last_mode_sent_seconds_{0.0};
    bool is_mode_line_due_{true};

    // Idle motion: drive (velocity) or jog (set_target in idle)
    MotionSource motion_source_{MotionSource::kNone};
    bool is_motion_holding_{false};
    float drive_command_velocity_{0.0F};
    float ramped_velocity_{0.0F};
    double last_drive_seconds_{0.0};

    // Stabilize target
    float target_meters_{0.0F};
    float ramped_target_meters_{0.0F};

    LqrControllerState lqr_{};
};

// `drive` speed clamped to the drive range and faded to 0 toward the soft limit over the braking
// distance plus a margin. Same rule as the app's drive_limits.dart.
[[nodiscard]] float drive_velocity_with_end_fade(float velocity, float cart_position_meters);

} // namespace pendulum::firmware

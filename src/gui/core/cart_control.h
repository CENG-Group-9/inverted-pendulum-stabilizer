#pragma once
#include <array>
#include <optional>
#include <string_view>

#include "core/pendulum_link.h"
#include "core/protocol.h"

namespace pendulum::gui {
// Cart control shaping, ported from the mobile app (target_logic.dart, drive_limits.dart and
// the tick logic of pendulum_session.dart).

// The mobile app sends set_target / drive every 50 ms while one is wanted.
inline constexpr double kCartCommandIntervalSeconds = 0.05;
// A held Left / Right moves the target at 0.4 of the rail half travel per second.
inline constexpr double kHoldTargetSpeedMetersPerSecond = 0.4 * kRailHalfTravelMeters;
// A long frame never moves the held target by more than this.
inline constexpr double kMaximumHoldStepSeconds = 0.2;
// After hold_upright / swing_up no drive goes out until the new mode shows in telemetry.
inline constexpr double kDriveSuppressionAfterModeCommandSeconds = 1.0;
inline constexpr std::array<double, 3> kDriveSpeedChoicesMetersPerSecond{0.1, 0.2, 0.3};
inline constexpr double kDriveDefaultSpeedMetersPerSecond = 0.2;
// The cart counts as near the soft limit within this distance of it.
inline constexpr double kSoftLimitWarningMarginMeters = 0.03;

enum class HoldDirection { None, Left, Right };

// -1 for Left, 0 for None, +1 for Right.
[[nodiscard]] int hold_direction_sign(HoldDirection direction);

// Limits a target to +-kTargetLimitMeters.
[[nodiscard]] double clamp_target_meters(double target_meters);

// The target after one held-key step; stays inside the target limit.
[[nodiscard]] double advance_hold_target_meters(double target_meters, HoldDirection direction,
                                                double elapsed_seconds);

// Distance before the soft limit over which a drive toward it fades to 0: braking distance plus
// a margin.
[[nodiscard]] double drive_end_fade_distance_meters(double speed_meters_per_second);

// Clamps to the drive range and fades the part toward a rail end.
[[nodiscard]] double drive_velocity_with_end_fade(double velocity_meters_per_second,
                                                  double cart_position_meters);

// True when |position| is within kSoftLimitWarningMarginMeters of the soft limit, or beyond it.
[[nodiscard]] bool is_near_soft_limit(double cart_position_meters);

// What the arrow keys and the target slider do now, as in the mobile app: in idle they drive
// the belt directly; in hold_upright they move the target; not while swinging up, faulted,
// stopped, without fresh telemetry, or while the device has not reported its mode.
enum class CartControlMode { Blocked, Drive, Target };

struct CartControlAvailability {
    CartControlMode mode{CartControlMode::Blocked};
    std::string_view block_reason; // set only when blocked
};

[[nodiscard]] CartControlAvailability cart_control_availability(const PendulumLink& link);

// Turns the wanted cart motion (held direction, target requests) into set_target and drive
// commands at the mobile cadence. Driven by explicit calls with the current time.
class CartController {
  public:
    void set_drive_speed(double speed_meters_per_second);
    [[nodiscard]] double drive_speed() const { return drive_speed_meters_per_second_; }
    // The target last asked for by the slider, Center or a held key.
    [[nodiscard]] double target_meters() const { return target_meters_; }
    [[nodiscard]] HoldDirection hold_direction() const { return hold_direction_; }
    // True while a nonzero drive is on the wire.
    [[nodiscard]] bool is_driving() const { return is_drive_line_active_; }

    // The target to send; it goes out at the next update that is due, so a slider moving every
    // frame still produces one command per interval, and the last value always goes out.
    void request_target(double target_meters);
    // The direction held right now (keys or on-screen buttons); call it every frame. A target
    // requested while a direction is held wins: the hold is ignored until it is released.
    void set_hold_direction(HoldDirection direction);

    // Call right after swing_up / hold_upright was sent: ends a running drive, resets the target
    // to 0 (as the device does) and keeps drives from going out until telemetry shows the mode.
    void on_mode_command_sent(PendulumLink& link, double now_seconds);
    // Stops a running drive and forgets a pending target.
    void release_inputs(PendulumLink& link);

    void update(PendulumLink& link, double now_seconds);

  private:
    void stop_drive_line(PendulumLink& link);
    void update_drive(PendulumLink& link, double now_seconds, bool is_send_due);
    void update_target(PendulumLink& link, double now_seconds, double elapsed_seconds,
                       bool is_send_due);
    void send_pending_target(PendulumLink& link, double now_seconds);

    double drive_speed_meters_per_second_{kDriveDefaultSpeedMetersPerSecond};
    double target_meters_{0.0};
    [[nodiscard]] HoldDirection effective_hold_direction() const;

    HoldDirection hold_direction_{HoldDirection::None};
    bool is_hold_ignored_{false};
    bool is_target_pending_{false};
    bool is_drive_line_active_{false};
    std::optional<double> last_update_seconds_;
    std::optional<double> last_send_seconds_;
    std::optional<double> drive_suppressed_until_seconds_;
};
} // namespace pendulum::gui

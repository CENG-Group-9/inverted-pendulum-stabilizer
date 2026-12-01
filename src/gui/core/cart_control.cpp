#include "core/cart_control.h"

#include <algorithm>
#include <cmath>

#include "core/simulation_constants.h"

namespace pendulum::gui {
namespace {
// Absorbs floating point error when comparing the send interval.
constexpr double kIntervalToleranceSeconds = 1e-9;
} // namespace

int hold_direction_sign(HoldDirection direction) {
    switch (direction) {
    case HoldDirection::Left:
        return -1;
    case HoldDirection::Right:
        return 1;
    case HoldDirection::None:
        break;
    }
    return 0;
}

double clamp_target_meters(double target_meters) {
    return std::clamp(target_meters, -kTargetLimitMeters, kTargetLimitMeters);
}

double advance_hold_target_meters(double target_meters, HoldDirection direction,
                                  double elapsed_seconds) {
    return clamp_target_meters(target_meters + hold_direction_sign(direction) *
                                                   kHoldTargetSpeedMetersPerSecond *
                                                   elapsed_seconds);
}

double drive_end_fade_distance_meters(double speed_meters_per_second) {
    return speed_meters_per_second * speed_meters_per_second /
               (2.0 * kDriveAccelerationLimitMetersPerSecondSquared) +
           kDriveEndFadeMarginMeters;
}

double drive_velocity_with_end_fade(double velocity_meters_per_second,
                                    double cart_position_meters) {
    const double clamped = std::clamp(velocity_meters_per_second, -kDriveMaximumSpeedMetersPerSecond,
                                      kDriveMaximumSpeedMetersPerSecond);
    if (clamped == 0.0) {
        return 0.0;
    }
    const double meters_to_soft_limit = clamped > 0.0 ? kTargetLimitMeters - cart_position_meters
                                                      : cart_position_meters + kTargetLimitMeters;
    const double fade = std::clamp(
        meters_to_soft_limit / drive_end_fade_distance_meters(std::abs(clamped)), 0.0, 1.0);
    return clamped * fade;
}

bool is_near_soft_limit(double cart_position_meters) {
    return std::abs(cart_position_meters) >= kTargetLimitMeters - kSoftLimitWarningMarginMeters;
}

CartControlAvailability cart_control_availability(const PendulumLink& link) {
    if (const auto reason = link.command_block_reason(CommandKind::Drive)) {
        return {CartControlMode::Blocked, *reason};
    }
    const std::optional<PendulumMode>& mode = link.mode();
    if (!mode) {
        // A target set in an unknown mode would be followed with no dead-man to stop it.
        return {CartControlMode::Blocked, "Device mode unknown"};
    }
    if (mode == PendulumMode::SwingUp) {
        return {CartControlMode::Blocked, "Swing-up in progress"};
    }
    if (mode == PendulumMode::Idle) {
        return {CartControlMode::Drive, {}};
    }
    return {CartControlMode::Target, {}};
}

void CartController::set_drive_speed(double speed_meters_per_second) {
    drive_speed_meters_per_second_ =
        std::clamp(speed_meters_per_second, 0.0, kDriveMaximumSpeedMetersPerSecond);
}

void CartController::request_target(double target_meters) {
    target_meters_ = clamp_target_meters(target_meters);
    is_target_pending_ = true;
    is_hold_ignored_ = hold_direction_ != HoldDirection::None;
}

void CartController::set_hold_direction(HoldDirection direction) {
    hold_direction_ = direction;
    if (direction == HoldDirection::None) {
        is_hold_ignored_ = false;
    }
}

HoldDirection CartController::effective_hold_direction() const {
    return is_hold_ignored_ ? HoldDirection::None : hold_direction_;
}

void CartController::stop_drive_line(PendulumLink& link) {
    if (!is_drive_line_active_) {
        return;
    }
    is_drive_line_active_ = false;
    // Best effort: when the link refuses, the device's dead-man stops the cart anyway.
    [[maybe_unused]] const std::optional<int> command_id = link.send_drive(0.0);
}

void CartController::on_mode_command_sent(PendulumLink& link, double now_seconds) {
    release_inputs(link);
    target_meters_ = 0.0; // the device starts a new run at target 0
    drive_suppressed_until_seconds_ = now_seconds + kDriveSuppressionAfterModeCommandSeconds;
}

void CartController::release_inputs(PendulumLink& link) {
    stop_drive_line(link);
    is_target_pending_ = false;
}

void CartController::send_pending_target(PendulumLink& link, double now_seconds) {
    if (link.send_set_target(target_meters_)) {
        is_target_pending_ = false;
        last_send_seconds_ = now_seconds;
    }
}

void CartController::update(PendulumLink& link, double now_seconds) {
    const double elapsed_seconds =
        last_update_seconds_
            ? std::clamp(now_seconds - *last_update_seconds_, 0.0, kMaximumHoldStepSeconds)
            : 0.0;
    last_update_seconds_ = now_seconds;

    const CartControlAvailability availability = cart_control_availability(link);
    if (availability.mode != CartControlMode::Drive) {
        stop_drive_line(link);
    }
    if (availability.mode == CartControlMode::Blocked) {
        is_target_pending_ = false;
        return;
    }
    const bool is_send_due = !last_send_seconds_ ||
                             now_seconds - *last_send_seconds_ >=
                                 kCartCommandIntervalSeconds - kIntervalToleranceSeconds;
    if (availability.mode == CartControlMode::Drive) {
        update_drive(link, now_seconds, is_send_due);
    } else {
        update_target(link, now_seconds, elapsed_seconds, is_send_due);
    }
}

// Idle: a requested target wins over the held key; otherwise the key drives the belt.
void CartController::update_drive(PendulumLink& link, double now_seconds, bool is_send_due) {
    if (drive_suppressed_until_seconds_ && now_seconds < *drive_suppressed_until_seconds_) {
        is_target_pending_ = false;
        return;
    }
    if (is_target_pending_) {
        stop_drive_line(link);
        if (is_send_due) {
            send_pending_target(link, now_seconds);
        }
        return;
    }
    const double wanted_velocity =
        hold_direction_sign(effective_hold_direction()) * drive_speed_meters_per_second_;
    const std::optional<Telemetry>& telemetry = link.latest_telemetry();
    const double faded_velocity = drive_velocity_with_end_fade(
        wanted_velocity, telemetry ? telemetry->cart_position_meters : 0.0);
    if (faded_velocity == 0.0) {
        stop_drive_line(link); // one drive 0 after a nonzero drive, then nothing
        return;
    }
    if (!is_send_due) {
        return;
    }
    if (link.send_drive(faded_velocity)) {
        is_drive_line_active_ = true;
        last_send_seconds_ = now_seconds;
    }
}

// Hold upright: a held key moves the target, the slider sets it; both go out at the interval.
void CartController::update_target(PendulumLink& link, double now_seconds, double elapsed_seconds,
                                   bool is_send_due) {
    if (effective_hold_direction() != HoldDirection::None) {
        target_meters_ = advance_hold_target_meters(target_meters_, effective_hold_direction(),
                                                    elapsed_seconds);
        is_target_pending_ = true;
    }
    if (is_target_pending_ && is_send_due) {
        send_pending_target(link, now_seconds);
    }
}
} // namespace pendulum::gui

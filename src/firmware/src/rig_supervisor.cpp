#include "rig_supervisor.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>

extern "C" {
#include "lqr_gains.h"
#include "rig_constants.h"
}

namespace pendulum::firmware {

namespace {

constexpr float kPi{3.14159265358979F};
constexpr double kControlPeriodSeconds{RIG_CONTROL_PERIOD_SECONDS};

// Telemetry at 50 Hz: every 4th control period of 5 ms
constexpr unsigned kStepsPerTelemetry{4};
constexpr double kTelemetryPeriodSeconds{kControlPeriodSeconds * kStepsPerTelemetry};
// Mode lines go out on the first telemetry period after this, so a gap never exceeds 200 ms
constexpr double kModeSendAfterSeconds{0.2 - 2.5 * kTelemetryPeriodSeconds};

constexpr double kHeartbeatTimeoutSeconds{1.0};
constexpr double kDriveDeadManSeconds{0.3};

// Rail: limit switches at the ends, soft limit at 90 % of that
constexpr float kLimitSwitchMeters{0.42F};
constexpr float kSoftLimitMeters{0.9F * kLimitSwitchMeters};
// In the balance modes a push further out is cut beyond the controller's travel limit
constexpr float kBalanceTravelLimitMeters{LQR_CART_TRAVEL_LIMIT_METERS};

// Direct drive and jog
constexpr float kDriveMaxSpeedMetersPerSecond{0.3F};
constexpr float kDriveAccelerationMetersPerSecondSquared{0.6F};
constexpr float kDriveEndFadeMarginMeters{0.01F};
constexpr float kDriveEndStopSpeedMetersPerSecond{0.005F};
constexpr float kJogPositionGainPerSecond{3.0F};
constexpr float kJogArrivedMeters{0.005F};
constexpr float kStandstillSpeedMetersPerSecond{0.02F};

// Velocity loop of drive and jog: feed-forward from the no-load speed at full duty, a
// proportional term and the dry friction of the cart
constexpr float kNoLoadSpeedMetersPerSecond{0.67F};
constexpr float kVelocityGainDutyPerMeterPerSecond{4.0F};
constexpr float kDryFrictionDuty{LQR_CART_DRY_FRICTION_NEWTONS / LQR_MAX_FORCE_NEWTONS};
constexpr float kFrictionFeedForwardMinSpeed{0.005F};
constexpr float kDriveMaxDuty{0.6F};

// Stabilize
constexpr float kTargetRampMetersPerSecond{0.8F * kLimitSwitchMeters};
constexpr float kRodFellRadians{40.0F * kPi / 180.0F};
constexpr float kHoldUprightMaxRadians{15.0F * kPi / 180.0F};

constexpr MotorCommand kDriverOff{false, 0.0F};
constexpr MotorCommand kBrake{true, 0.0F};

// Angle in (-pi, pi]
float wrap_angle(float angle_radians) {
    float wrapped = std::fmod(angle_radians, 2.0F * kPi);
    if (wrapped > kPi) {
        wrapped -= 2.0F * kPi;
    }
    if (wrapped <= -kPi) {
        wrapped += 2.0F * kPi;
    }
    return wrapped;
}

float sign_of(float value) {
    return value > 0.0F ? 1.0F : (value < 0.0F ? -1.0F : 0.0F);
}

std::string trim(const std::string& text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

std::vector<std::string> split_fields(const std::string& line) {
    std::vector<std::string> fields;
    std::size_t start{0};
    while (true) {
        const auto comma = line.find(',', start);
        fields.push_back(trim(line.substr(start, comma - start)));
        if (comma == std::string::npos) {
            return fields;
        }
        start = comma + 1;
    }
}

bool parse_int(const std::string& text, long& value) {
    if (text.empty()) {
        return false;
    }
    char* end{nullptr};
    errno = 0;
    value = std::strtol(text.c_str(), &end, 10);
    return errno == 0 && end != nullptr && *end == '\0';
}

bool parse_float(const std::string& text, float& value) {
    if (text.empty()) {
        return false;
    }
    char* end{nullptr};
    value = std::strtof(text.c_str(), &end);
    return end != nullptr && *end == '\0';
}

} // namespace

const char* rig_mode_wire_name(RigMode mode) {
    switch (mode) {
    case RigMode::kIdle:
        return "idle";
    case RigMode::kSwingUp:
        return "swing_up";
    case RigMode::kStabilize:
        return "stabilize";
    case RigMode::kEmergencyStop:
        return "emergency_stop";
    case RigMode::kFault:
        return "fault";
    }
    return "fault";
}

float drive_velocity_with_end_fade(float velocity, float cart_position_meters) {
    const float clamped =
        std::clamp(velocity, -kDriveMaxSpeedMetersPerSecond, kDriveMaxSpeedMetersPerSecond);
    if (clamped == 0.0F) {
        return 0.0F;
    }
    const float meters_to_soft_limit = clamped > 0.0F ? kSoftLimitMeters - cart_position_meters
                                                      : cart_position_meters + kSoftLimitMeters;
    const float fade_distance = clamped * clamped / (2.0F * kDriveAccelerationMetersPerSecondSquared)
                                + kDriveEndFadeMarginMeters;
    const float fade = std::clamp(meters_to_soft_limit / fade_distance, 0.0F, 1.0F);
    const float faded = clamped * fade;
    if (fade < 1.0F && std::fabs(faded) < kDriveEndStopSpeedMetersPerSecond) {
        return 0.0F;
    }
    return faded;
}

RigSupervisor::RigSupervisor(bool are_balance_modes_enabled)
    : are_balance_modes_enabled_{are_balance_modes_enabled} {
    lqr_controller_reset(&lqr_);
}

// ----- commands --------------------------------------------------------------------------

void RigSupervisor::on_client_connected() {
    // After a timeout only a heartbeat restores the link, not a bare connection
    if (!is_link_lost_reported_) {
        last_heartbeat_seconds_ = time_seconds_;
    }
    is_heartbeat_armed_ = true;
}

std::string RigSupervisor::handle_line(const std::string& raw_line) {
    const std::string line = trim(raw_line);
    if (line.empty()) {
        return {};
    }
    if (line == "heartbeat") {
        last_heartbeat_seconds_ = time_seconds_;
        is_heartbeat_armed_ = true;
        if (is_link_lost_reported_) {
            is_link_lost_reported_ = false;
            if (fault_ == "link_lost") {
                fault_.clear();
                // A fresh mode line right away clears the fault in the app
                is_mode_line_due_ = true;
            }
        }
        return {};
    }

    const std::vector<std::string> fields = split_fields(line);
    const std::string& kind = fields[0];
    long command_id{0};
    if (fields.size() < 2 || !parse_int(fields[1], command_id)) {
        // No command id: nothing to acknowledge
        return {};
    }

    std::string reason;
    bool has_value{false};
    float value{0.0F};
    if (kind == "set_target" || kind == "drive") {
        if (fields.size() != 3 || !parse_float(fields[2], value)) {
            reason = "bad_value";
        } else {
            has_value = true;
        }
    } else if (kind == "swing_up" || kind == "hold_upright" || kind == "idle"
               || kind == "emergency_stop") {
        if (fields.size() != 2) {
            reason = "bad_value";
        }
    } else {
        reason = "unknown_command";
    }
    if (reason.empty()) {
        reason = apply_command(kind, has_value, value);
    }

    char ack[64];
    if (reason.empty()) {
        std::snprintf(ack, sizeof(ack), "ack,%ld,1", command_id);
    } else {
        std::snprintf(ack, sizeof(ack), "ack,%ld,0,%s", command_id, reason.c_str());
    }
    return ack;
}

std::string RigSupervisor::apply_command(const std::string& kind, bool has_value, float value) {
    const bool is_stopped = mode_ == RigMode::kEmergencyStop || mode_ == RigMode::kFault;

    if (kind == "swing_up") {
        if (is_stopped) {
            return "not_idle";
        }
        if (!are_balance_modes_enabled_) {
            return "not_available";
        }
        begin_swing_up();
    } else if (kind == "hold_upright") {
        if (is_stopped) {
            return "not_idle";
        }
        if (!are_balance_modes_enabled_) {
            return "not_available";
        }
        if (mode_ == RigMode::kStabilize) {
            target_meters_ = 0.0F;
        } else if (std::fabs(wrap_angle(state_.pole_angle_radians)) <= kHoldUprightMaxRadians) {
            enter_stabilize(0.0F, state_.cart_position_meters);
        } else {
            begin_swing_up();
        }
    } else if (kind == "set_target") {
        if (mode_ != RigMode::kStabilize && mode_ != RigMode::kIdle) {
            return "not_stabilizing";
        }
        if (!has_value || !std::isfinite(value)) {
            return "bad_value";
        }
        target_meters_ = std::clamp(value, -kSoftLimitMeters, kSoftLimitMeters);
        if (mode_ == RigMode::kIdle) {
            // Jog: move to the target gently with the hanging rod
            if (motion_source_ != MotionSource::kJog) {
                ramped_velocity_ = state_.cart_velocity_meters_per_second;
            }
            motion_source_ = MotionSource::kJog;
            is_motion_holding_ = false;
        }
    } else if (kind == "drive") {
        if (mode_ != RigMode::kIdle) {
            return "not_idle";
        }
        if (!has_value || !std::isfinite(value)) {
            return "bad_value";
        }
        drive_command_velocity_ =
            std::clamp(value, -kDriveMaxSpeedMetersPerSecond, kDriveMaxSpeedMetersPerSecond);
        last_drive_seconds_ = time_seconds_;
        if (motion_source_ != MotionSource::kDrive) {
            motion_source_ = MotionSource::kDrive;
            ramped_velocity_ = state_.cart_velocity_meters_per_second;
        }
        is_motion_holding_ = false;
    } else if (kind == "idle") {
        release_motion();
        mode_ = RigMode::kIdle;
        fault_.clear();
    } else if (kind == "emergency_stop") {
        release_motion();
        mode_ = RigMode::kEmergencyStop;
    } else {
        return "unknown_command";
    }
    return {};
}

// ----- watchdog and faults ---------------------------------------------------------------

void RigSupervisor::check_heartbeat() {
    if (!is_heartbeat_armed_ || is_link_lost_reported_) {
        return;
    }
    if (time_seconds_ - last_heartbeat_seconds_ > kHeartbeatTimeoutSeconds) {
        is_link_lost_reported_ = true;
        on_link_lost();
    }
}

void RigSupervisor::on_link_lost() {
    // E-stop and fault stay latched, and an earlier fault keeps its name
    if (mode_ == RigMode::kEmergencyStop || mode_ == RigMode::kFault) {
        // nothing to change
    } else if (mode_ == RigMode::kStabilize) {
        // Keep balancing where the cart is
        target_meters_ = std::clamp(state_.cart_position_meters, -kSoftLimitMeters, kSoftLimitMeters);
    } else {
        // Never leave the cart moving
        release_motion();
        mode_ = RigMode::kIdle;
    }
    if (fault_.empty()) {
        raise_fault("link_lost", false);
    }
}

void RigSupervisor::release_motion() {
    motion_source_ = MotionSource::kNone;
    is_motion_holding_ = false;
    drive_command_velocity_ = 0.0F;
    ramped_velocity_ = 0.0F;
}

void RigSupervisor::raise_fault(const char* name, bool should_change_mode) {
    fault_ = name;
    if (should_change_mode && mode_ != RigMode::kEmergencyStop) {
        release_motion();
        mode_ = RigMode::kFault;
    }
    pending_events_.push_back(std::string{"fault,"} + name);
}

void RigSupervisor::begin_swing_up() {
    release_motion();
    mode_ = RigMode::kSwingUp;
    lqr_controller_reset(&lqr_);
}

void RigSupervisor::enter_stabilize(float target_meters, float ramped_target_meters) {
    release_motion();
    mode_ = RigMode::kStabilize;
    fault_.clear();
    target_meters_ = target_meters;
    ramped_target_meters_ = ramped_target_meters;
    lqr_controller_reset(&lqr_);
    // Near upright: balance at once, without the swing-up catch test
    lqr_.is_lqr_active = 1;
}

void RigSupervisor::check_limits(const LimitSwitchState& limit_switches) {
    // The encoder position backs up the switches (not fitted yet)
    const float position = state_.cart_position_meters;
    const float velocity = state_.cart_velocity_meters_per_second;
    const bool is_at_left = limit_switches.is_left_pressed || position <= -kLimitSwitchMeters;
    const bool is_at_right = limit_switches.is_right_pressed || position >= kLimitSwitchMeters;
    if (mode_ == RigMode::kEmergencyStop || mode_ == RigMode::kFault) {
        return;
    }
    // Moving into an end raises the fault; resting on it does not, so `idle` clears the fault
    // and the cart can be driven back. The dead band keeps encoder noise of a resting cart out.
    if (is_at_left && velocity < -kStandstillSpeedMetersPerSecond) {
        raise_fault("limit_switch_left", true);
    } else if (is_at_right && velocity > kStandstillSpeedMetersPerSecond) {
        raise_fault("limit_switch_right", true);
    }
}

// ----- control period --------------------------------------------------------------------

MotorCommand RigSupervisor::step(const PendulumState& measured_state,
                                 const LimitSwitchState& limit_switches,
                                 std::vector<std::string>& broadcast_lines) {
    time_seconds_ += kControlPeriodSeconds;
    state_ = measured_state;

    check_heartbeat();
    check_limits(limit_switches);
    if (mode_ == RigMode::kStabilize
        && std::fabs(wrap_angle(state_.pole_angle_radians)) > kRodFellRadians) {
        raise_fault("rod_fell", true);
    }

    MotorCommand command{kDriverOff};
    switch (mode_) {
    case RigMode::kIdle:
        command = idle_command();
        break;
    case RigMode::kStabilize:
        command = stabilize_command();
        break;
    case RigMode::kSwingUp:
        command = swing_up_command();
        break;
    case RigMode::kEmergencyStop:
        command = kBrake;
        break;
    case RigMode::kFault:
        command = kDriverOff;
        break;
    }
    command = guard_rail_ends(command, limit_switches);

    ++step_count_;
    if (step_count_ % kStepsPerTelemetry == 0) {
        for (std::string& event : pending_events_) {
            broadcast_lines.push_back(std::move(event));
        }
        pending_events_.clear();

        char telemetry[96];
        std::snprintf(telemetry, sizeof(telemetry), "%.5f,%.5f,%.5f,%.5f",
                      static_cast<double>(state_.cart_position_meters),
                      static_cast<double>(state_.cart_velocity_meters_per_second),
                      static_cast<double>(wrap_angle(state_.pole_angle_radians)),
                      static_cast<double>(state_.pole_angular_velocity_radians_per_second));
        broadcast_lines.emplace_back(telemetry);

        if (is_mode_line_due_ || mode_ != last_sent_mode_
            || time_seconds_ - last_mode_sent_seconds_ >= kModeSendAfterSeconds) {
            is_mode_line_due_ = false;
            last_sent_mode_ = mode_;
            last_mode_sent_seconds_ = time_seconds_;
            append_mode_lines(broadcast_lines);
        }
    }
    return command;
}

void RigSupervisor::append_mode_lines(std::vector<std::string>& lines) const {
    lines.push_back(std::string{"mode,"} + rig_mode_wire_name(mode_));
    // An active fault is repeated after every mode line so the app keeps showing it
    if (!fault_.empty()) {
        lines.push_back("fault," + fault_);
    }
}

float RigSupervisor::velocity_loop_duty(float reference_velocity) const {
    float duty = reference_velocity / kNoLoadSpeedMetersPerSecond
                 + kVelocityGainDutyPerMeterPerSecond
                       * (reference_velocity - state_.cart_velocity_meters_per_second);
    if (std::fabs(reference_velocity) > kFrictionFeedForwardMinSpeed) {
        duty += sign_of(reference_velocity) * kDryFrictionDuty;
    }
    return std::clamp(duty, -kDriveMaxDuty, kDriveMaxDuty);
}

MotorCommand RigSupervisor::idle_command() {
    if (motion_source_ == MotionSource::kNone) {
        return kDriverOff;
    }
    if (motion_source_ == MotionSource::kDrive
        && time_seconds_ - last_drive_seconds_ > kDriveDeadManSeconds) {
        // Dead-man: no drive line for a while, ramp to 0 and hold
        drive_command_velocity_ = 0.0F;
    }
    if (is_motion_holding_) {
        return kBrake;
    }

    const float position = state_.cart_position_meters;
    float wanted{0.0F};
    bool has_arrived{false};
    if (motion_source_ == MotionSource::kDrive) {
        wanted = drive_velocity_with_end_fade(drive_command_velocity_, position);
        has_arrived = wanted == 0.0F;
    } else {
        const float error = target_meters_ - position;
        wanted = drive_velocity_with_end_fade(kJogPositionGainPerSecond * error, position);
        has_arrived = std::fabs(error) < kJogArrivedMeters || wanted == 0.0F;
        if (has_arrived) {
            wanted = 0.0F;
        }
    }

    const float max_change =
        kDriveAccelerationMetersPerSecondSquared * static_cast<float>(kControlPeriodSeconds);
    ramped_velocity_ += std::clamp(wanted - ramped_velocity_, -max_change, max_change);
    if (has_arrived && ramped_velocity_ == 0.0F
        && std::fabs(state_.cart_velocity_meters_per_second) < kStandstillSpeedMetersPerSecond) {
        is_motion_holding_ = true;
        return kBrake;
    }
    return MotorCommand{true, velocity_loop_duty(ramped_velocity_)};
}

MotorCommand RigSupervisor::stabilize_command() {
    const float max_change = kTargetRampMetersPerSecond * static_cast<float>(kControlPeriodSeconds);
    ramped_target_meters_ +=
        std::clamp(target_meters_ - ramped_target_meters_, -max_change, max_change);
    // The controller balances around x = 0; shifting the position moves its target
    PendulumState shifted = state_;
    shifted.cart_position_meters -= ramped_target_meters_;
    return MotorCommand{true, lqr_controller_step(&lqr_, &shifted)};
}

MotorCommand RigSupervisor::swing_up_command() {
    const float command = lqr_controller_step(&lqr_, &state_);
    if (lqr_.is_lqr_active) {
        // Caught: the controller already balances around the centre
        mode_ = RigMode::kStabilize;
        fault_.clear();
        target_meters_ = 0.0F;
        ramped_target_meters_ = 0.0F;
    }
    return MotorCommand{true, command};
}

MotorCommand RigSupervisor::guard_rail_ends(MotorCommand command,
                                            const LimitSwitchState& limit_switches) const {
    const float position = state_.cart_position_meters;
    const bool is_balancing = mode_ == RigMode::kStabilize || mode_ == RigMode::kSwingUp;
    const float limit = is_balancing ? kBalanceTravelLimitMeters : kSoftLimitMeters;
    const bool blocks_right = limit_switches.is_right_pressed || position >= limit;
    const bool blocks_left = limit_switches.is_left_pressed || position <= -limit;
    if ((blocks_right && command.duty_ratio > 0.0F) || (blocks_left && command.duty_ratio < 0.0F)) {
        command.duty_ratio = 0.0F;
    }
    if (!std::isfinite(command.duty_ratio)) {
        command.duty_ratio = 0.0F;
    }
    return command;
}

} // namespace pendulum::firmware

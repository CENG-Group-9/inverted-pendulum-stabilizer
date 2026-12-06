#include "safety.h"

#include <cmath>

// ==== SafetyMonitor ====

namespace pendulum::firmware {

namespace {

[[nodiscard]] bool is_finite_input(const SafetyInput& input) {
    return std::isfinite(input.position_radians) && std::isfinite(input.speed_radians_per_second) &&
           std::isfinite(input.applied_duty_ratio);
}

} // namespace

SafetyMonitor::SafetyMonitor(const SafetyLimits& limits) : limits_{limits} {}

void SafetyMonitor::feed_command_watchdog() {
    seconds_since_command_ = 0.0F;
}

SafetyFault SafetyMonitor::evaluate(const SafetyInput& input, float elapsed_seconds) {
    // Hata kilitlidir: ilk neden korunur
    if (fault_ != SafetyFault::None) {
        return fault_;
    }

    const float safe_elapsed_seconds{elapsed_seconds > 0.0F ? elapsed_seconds : 0.0F};

    if (!is_finite_input(input)) {
        fault_ = SafetyFault::InvalidMeasurement;
        return fault_;
    }

    if (std::abs(input.position_radians) > limits_.max_position_radians) {
        fault_ = SafetyFault::PositionLimit;
        return fault_;
    }

    if (std::abs(input.speed_radians_per_second) > limits_.max_speed_radians_per_second) {
        fault_ = SafetyFault::Overspeed;
        return fault_;
    }

    if (std::abs(input.index_error_counts) > limits_.max_index_error_counts) {
        fault_ = SafetyFault::EncoderCountLoss;
        return fault_;
    }

    const bool is_driving{std::abs(input.applied_duty_ratio) >= limits_.stall_duty_ratio_threshold};
    const bool is_standing_still{std::abs(input.speed_radians_per_second) < limits_.stall_speed_radians_per_second};
    seconds_stalled_ = (is_driving && is_standing_still) ? seconds_stalled_ + safe_elapsed_seconds : 0.0F;
    if (seconds_stalled_ > limits_.stall_timeout_seconds) {
        fault_ = SafetyFault::StallOrEncoderFailure;
        return fault_;
    }

    seconds_since_command_ += safe_elapsed_seconds;
    if (seconds_since_command_ > limits_.command_timeout_seconds) {
        fault_ = SafetyFault::CommandTimeout;
        return fault_;
    }

    return fault_;
}

SafetyFault SafetyMonitor::fault() const {
    return fault_;
}

bool SafetyMonitor::has_fault() const {
    return fault_ != SafetyFault::None;
}

void SafetyMonitor::reset() {
    fault_ = SafetyFault::None;
    seconds_since_command_ = 0.0F;
    seconds_stalled_ = 0.0F;
}

const char* to_string(SafetyFault fault) {
    switch (fault) {
    case SafetyFault::None:
        return "None";
    case SafetyFault::InvalidMeasurement:
        return "InvalidMeasurement";
    case SafetyFault::PositionLimit:
        return "PositionLimit";
    case SafetyFault::Overspeed:
        return "Overspeed";
    case SafetyFault::StallOrEncoderFailure:
        return "StallOrEncoderFailure";
    case SafetyFault::CommandTimeout:
        return "CommandTimeout";
    case SafetyFault::EncoderCountLoss:
        return "EncoderCountLoss";
    }
    return "Unknown";
}

} // namespace pendulum::firmware

// ==== ControlSupervisor ====

namespace pendulum::firmware {

ControlSupervisor::ControlSupervisor(const SupervisorLimits& limits) : limits_{limits} {}

StartRejection ControlSupervisor::check_start_conditions(const SupervisorInput& input) const {
    if (!limits_.is_pendulum_required) {
        return StartRejection::None;
    }
    if (!limits_.are_sensors_calibrated) {
        return StartRejection::SensorsNotCalibrated;
    }
    if (!input.is_angle_known) {
        return StartRejection::AngleUnknown;
    }
    if (!(std::abs(input.pendulum_angle_radians) <= limits_.start_window_radians)) {
        return StartRejection::OutsideStartWindow;
    }
    return StartRejection::None;
}

void ControlSupervisor::enter_fault(ControlFault fault) {
    mode_ = ControlMode::Faulted;
    fault_ = fault;
}

SupervisorDecision ControlSupervisor::update(const SupervisorInput& input) {
    StartRejection start_rejection{StartRejection::None};

    if (mode_ != ControlMode::Faulted) {
        if (input.safety_fault != SafetyFault::None) {
            enter_fault(ControlFault::Safety);
        } else if (input.has_loop_overrun) {
            enter_fault(ControlFault::LoopOverrun);
        } else if (input.has_sensor_failure) {
            enter_fault(ControlFault::SensorFailure);
        }
    }

    switch (mode_) {
    case ControlMode::Faulted:
        // Hata ancak operatör onayıyla ve nedeni ortadan kalkmışsa temizlenir
        if (input.command == OperatorCommand::ClearFault && input.safety_fault == SafetyFault::None &&
            !input.has_loop_overrun && !input.has_sensor_failure) {
            mode_ = ControlMode::Disarmed;
            fault_ = ControlFault::None;
        }
        break;
    case ControlMode::Disarmed:
        if (input.command == OperatorCommand::Start) {
            start_rejection = check_start_conditions(input);
            if (start_rejection == StartRejection::None) {
                mode_ = ControlMode::Running;
            }
        }
        break;
    case ControlMode::Running:
        if (input.command == OperatorCommand::Stop) {
            mode_ = ControlMode::Disarmed;
        } else if (limits_.is_pendulum_required &&
                   (!input.is_angle_known || !(std::abs(input.pendulum_angle_radians) <= limits_.fall_limit_radians))) {
            enter_fault(ControlFault::PendulumFell);
        }
        break;
    }

    return SupervisorDecision{mode_, fault_, start_rejection};
}

ControlMode ControlSupervisor::mode() const {
    return mode_;
}

ControlFault ControlSupervisor::fault() const {
    return fault_;
}

const char* to_string(ControlMode mode) {
    switch (mode) {
    case ControlMode::Disarmed:
        return "Disarmed";
    case ControlMode::Running:
        return "Running";
    case ControlMode::Faulted:
        return "Faulted";
    }
    return "Unknown";
}

const char* to_string(ControlFault fault) {
    switch (fault) {
    case ControlFault::None:
        return "None";
    case ControlFault::Safety:
        return "Safety";
    case ControlFault::PendulumFell:
        return "PendulumFell";
    case ControlFault::LoopOverrun:
        return "LoopOverrun";
    case ControlFault::SensorFailure:
        return "SensorFailure";
    }
    return "Unknown";
}

const char* to_string(StartRejection rejection) {
    switch (rejection) {
    case StartRejection::None:
        return "None";
    case StartRejection::SensorsNotCalibrated:
        return "SensorsNotCalibrated";
    case StartRejection::AngleUnknown:
        return "AngleUnknown";
    case StartRejection::OutsideStartWindow:
        return "OutsideStartWindow";
    }
    return "Unknown";
}

} // namespace pendulum::firmware

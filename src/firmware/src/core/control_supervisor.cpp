#include "core/control_supervisor.h"

#include <cmath>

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

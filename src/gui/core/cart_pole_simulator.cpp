#include "core/cart_pole_simulator.h"

#include <algorithm>
#include <cmath>

#include "core/lqr_design.h"
#include "core/simulation_constants.h"

namespace pendulum::gui {
namespace {
constexpr double kFullTurnRadians = 2.0 * std::numbers::pi;
constexpr double kDegreesPerRadian = 180.0 / std::numbers::pi;
constexpr double kRodEncoderRadiansPerCount = kFullTurnRadians / kRodEncoderCountsPerRevolution;
constexpr double kCouplingMass = kPendulumMassKilograms * kPendulumCentreOfMassMeters;
// The motor rotor inertia acts as extra cart mass on the belt.
constexpr double kTotalMassKilograms =
    kCartMassKilograms + kMotorReflectedMassKilograms + kPendulumMassKilograms;
constexpr double kGravityTorqueGain = kCouplingMass * kGravityMetersPerSecondSquared;
// Energy gap between hanging at rest and upright at rest.
constexpr double kEnergyGapJoules = 2.0 * kGravityTorqueGain;
constexpr double kHangingNearAngleRadians = 0.12;
constexpr double kBottomOffsetLimitRadians = 1.0;
constexpr double kSmoothSignSaturation = 8.0;
constexpr double kHalf = 0.5;
constexpr double kRungeKuttaWeight = 2.0;
constexpr double kRungeKuttaDivisor = 6.0;
constexpr double kLowEnergyPumpLowerLimit = -1.0;
constexpr double kLowEnergyDeficitLowerLimit = -1.2;
constexpr double kEnergyDeficitUpperLimit = 1.2;
constexpr double kStepSeconds = kIntegrationStepSeconds;

double sign_of(double value) {
    if (value > 0.0) {
        return 1.0;
    }
    return value < 0.0 ? -1.0 : 0.0;
}

double smooth_sign(double value) {
    if (value > kSmoothSignSaturation) {
        return 1.0;
    }
    if (value < -kSmoothSignSaturation) {
        return -1.0;
    }
    const double exponential = std::exp(2.0 * value);
    return (exponential - 1.0) / (exponential + 1.0);
}

// Clamps the speed to the drive range and fades the part toward a rail end.
double drive_velocity_with_end_fade(double velocity_meters_per_second, double cart_position_meters) {
    const double clamped = std::clamp(velocity_meters_per_second, -kDriveMaximumSpeedMetersPerSecond,
                                      kDriveMaximumSpeedMetersPerSecond);
    if (clamped == 0.0) {
        return 0.0;
    }
    const double meters_to_soft_limit = clamped > 0.0 ? kTargetLimitMeters - cart_position_meters
                                                      : cart_position_meters + kTargetLimitMeters;
    const double fade_distance_meters =
        clamped * clamped / (2.0 * kDriveAccelerationLimitMetersPerSecondSquared) +
        kDriveEndFadeMarginMeters;
    return clamped * std::clamp(meters_to_soft_limit / fade_distance_meters, 0.0, 1.0);
}
} // namespace

CartPoleSimulator::CartPoleSimulator(const SimulatorInitialState& initial_state)
    : cart_position_meters_{initial_state.cart_position_meters},
      rod_angle_radians_{initial_state.rod_angle_radians},
      mode_{initial_state.mode} {
    measured_angle_radians_ = quantise_rod_angle(rod_angle_radians_);
    previous_measured_angle_radians_ = measured_angle_radians_;
    measured_cart_position_meters_ = quantise_cart_position(cart_position_meters_);
    previous_measured_cart_position_meters_ = measured_cart_position_meters_;
    if (initial_state.mode == PendulumMode::Stabilize) {
        target_meters_ = initial_state.cart_position_meters;
        ramped_target_meters_ = initial_state.cart_position_meters;
        observer_state_[0] = measured_cart_position_meters_;
        observer_state_[2] = wrap_radians(measured_angle_radians_);
    }
}

double CartPoleSimulator::elapsed_seconds() const {
    return static_cast<double>(step_count_) * kIntegrationStepSeconds;
}

double CartPoleSimulator::reported_cart_velocity() const {
    return is_observer_active() ? observer_state_[1] : estimated_cart_velocity_meters_per_second_;
}

double CartPoleSimulator::reported_angular_velocity() const {
    return is_observer_active() ? observer_state_[3]
                                : estimated_angular_velocity_radians_per_second_;
}

double CartPoleSimulator::reported_target_meters() const {
    switch (mode_) {
    case PendulumMode::Stabilize:
        return target_meters_;
    case PendulumMode::SwingUp:
        return 0.0;
    case PendulumMode::Idle:
        if (is_jog_active_) {
            return target_meters_;
        }
        return measured_cart_position_meters_;
    case PendulumMode::EmergencyStop:
    case PendulumMode::Fault:
        return measured_cart_position_meters_;
    }
    return measured_cart_position_meters_;
}

Telemetry CartPoleSimulator::telemetry() const {
    Telemetry sample{};
    sample.time_seconds = elapsed_seconds();
    sample.cart_position_meters = measured_cart_position_meters_;
    sample.cart_velocity_meters_per_second = reported_cart_velocity();
    sample.rod_angle_radians = wrap_radians(measured_angle_radians_);
    sample.rod_angular_velocity_radians_per_second = reported_angular_velocity();
    return sample;
}

double CartPoleSimulator::measured_angle_degrees_absolute() const {
    return std::abs(wrap_radians(measured_angle_radians_)) * kDegreesPerRadian;
}

// Whole counts of 2400 per revolution, as the rod encoder reports them.
double CartPoleSimulator::quantise_rod_angle(double angle_radians) {
    return std::round(angle_radians / kRodEncoderRadiansPerCount) * kRodEncoderRadiansPerCount;
}

// Whole counts of 440 per revolution, as the motor's Hall encoder reports them.
double CartPoleSimulator::quantise_cart_position(double position_meters) {
    return std::round(position_meters / kCartMetersPerEncoderCount) * kCartMetersPerEncoderCount;
}

Ack CartPoleSimulator::accept(const Command& command) {
    return Ack{.id = command.id, .is_accepted = true, .reason = {}};
}

Ack CartPoleSimulator::reject(const Command& command, const std::string& reason) {
    return Ack{.id = command.id, .is_accepted = false, .reason = reason};
}

void CartPoleSimulator::notify_heartbeat() {
    last_heartbeat_seconds_ = elapsed_seconds();
}

Ack CartPoleSimulator::handle_command(const Command& command) {
    switch (command.kind) {
    case CommandKind::SwingUp:
        if (mode_ == PendulumMode::EmergencyStop || mode_ == PendulumMode::Fault) {
            return reject(command, "not_idle");
        }
        if (controller_ == ControllerKind::Manual) {
            return reject(command, "manual_controller");
        }
        if (!controller_design().is_valid) {
            return reject(command, "design_failed");
        }
        begin_swing_up(false);
        return accept(command);
    case CommandKind::HoldUpright:
        return handle_hold_upright(command);
    case CommandKind::SetTarget:
        return handle_set_target(command);
    case CommandKind::Drive:
        return handle_drive(command);
    case CommandKind::Idle:
        enter_idle();
        return accept(command);
    case CommandKind::EmergencyStop:
        mode_ = PendulumMode::EmergencyStop;
        is_jog_active_ = false;
        is_drive_active_ = false;
        is_centring_ = false;
        return accept(command);
    case CommandKind::SetController:
        return handle_set_controller(command);
    }
    return reject(command, "unknown_command");
}

Ack CartPoleSimulator::handle_hold_upright(const Command& command) {
    if (mode_ == PendulumMode::EmergencyStop || mode_ == PendulumMode::Fault) {
        return reject(command, "not_idle");
    }
    if (controller_ == ControllerKind::Manual) {
        return reject(command, "manual_controller");
    }
    if (!controller_design().is_valid) {
        return reject(command, "design_failed");
    }
    if (mode_ == PendulumMode::Stabilize) {
        target_meters_ = 0.0;
    } else if (measured_angle_degrees_absolute() <= kHoldUprightMaximumAngleDegrees) {
        enter_stabilize(0.0);
    } else {
        begin_swing_up(true);
    }
    return accept(command);
}

Ack CartPoleSimulator::handle_set_target(const Command& command) {
    if (mode_ != PendulumMode::Stabilize && mode_ != PendulumMode::Idle) {
        return reject(command, "not_stabilizing");
    }
    target_meters_ = std::clamp(command.target_cart_position_meters, -kTargetLimitMeters,
                                kTargetLimitMeters);
    if (mode_ == PendulumMode::Idle) {
        is_jog_active_ = true;
        is_drive_active_ = false;
    }
    return accept(command);
}

Ack CartPoleSimulator::handle_drive(const Command& command) {
    if (mode_ != PendulumMode::Idle) {
        return reject(command, "not_idle");
    }
    if (!std::isfinite(command.drive_velocity_meters_per_second)) {
        return reject(command, "bad_value");
    }
    drive_commanded_velocity_meters_per_second_ =
        std::clamp(command.drive_velocity_meters_per_second, -kDriveMaximumSpeedMetersPerSecond,
                   kDriveMaximumSpeedMetersPerSecond);
    last_drive_command_seconds_ = elapsed_seconds();
    if (!is_drive_active_) {
        is_drive_active_ = true;
        is_drive_holding_ = false;
        drive_ramped_velocity_meters_per_second_ = estimated_cart_velocity_meters_per_second_;
    }
    is_jog_active_ = false;
    return accept(command);
}

// Only an idle rig can change controller; a running rod must not lose its balancer.
Ack CartPoleSimulator::handle_set_controller(const Command& command) {
    if (command.controller == ControllerKind::Rl) {
        return reject(command, "RL policy not available in simulation");
    }
    if (mode_ != PendulumMode::Idle) {
        return reject(command, "not_idle");
    }
    controller_ = command.controller;
    return accept(command);
}

void CartPoleSimulator::enter_idle() {
    mode_ = PendulumMode::Idle;
    is_jog_active_ = false;
    is_drive_active_ = false;
    is_centring_ = false;
    fault_.reset();
}

void CartPoleSimulator::begin_swing_up(bool is_centring) {
    mode_ = PendulumMode::SwingUp;
    is_jog_active_ = false;
    is_drive_active_ = false;
    is_centring_ = is_centring;
    centred_seconds_ = 0.0;
    is_catch_armed_ = measured_angle_degrees_absolute() > kSwingCatchArmAngleDegrees;
    is_low_energy_phase_ = !is_catch_armed_ && !is_centring;
    bottom_crossings_ = 0;
    previous_hanging_offset_sign_ = 0.0;
    kick_direction_ = measured_cart_position_meters_ > 0.0 ? -1.0 : 1.0;
}

void CartPoleSimulator::enter_stabilize(double target_meters) {
    mode_ = PendulumMode::Stabilize;
    fault_.reset();
    target_meters_ = target_meters;
    ramped_target_meters_ = measured_cart_position_meters_;
    observer_state_[0] = measured_cart_position_meters_;
    observer_state_[1] = estimated_cart_velocity_meters_per_second_;
    observer_state_[2] = wrap_radians(measured_angle_radians_);
    observer_state_[3] = estimated_angular_velocity_radians_per_second_;
    observer_state_[4] = 0.0;
}

// Kalman filter on the linearised model plus a cart voltage disturbance (friction estimate).
void CartPoleSimulator::update_observer() {
    const ControllerDesign& design = controller_design();
    Observer predicted{};
    for (std::size_t row = 0; row < 4; ++row) {
        double value = design.model.input_transition[row][0] *
                       (applied_voltage_volts_ + observer_state_[4]);
        for (std::size_t column = 0; column < 4; ++column) {
            value += design.model.state_transition[row][column] * observer_state_[column];
        }
        predicted[row] = value;
    }
    predicted[4] = observer_state_[4];
    const double position_innovation = measured_cart_position_meters_ - predicted[0];
    const double angle_innovation = wrap_radians(measured_angle_radians_) - predicted[2];
    for (std::size_t row = 0; row < observer_state_.size(); ++row) {
        observer_state_[row] = predicted[row] + design.observer_gains[row][0] * position_innovation +
                               design.observer_gains[row][1] * angle_innovation;
    }
}

void CartPoleSimulator::advance(double delta_seconds) {
    if (!std::isfinite(delta_seconds) || delta_seconds < 0.0) {
        return;
    }
    pending_seconds_ += std::min(delta_seconds, kMaximumCatchUpSeconds);
    while (pending_seconds_ >= kIntegrationStepSeconds) {
        pending_seconds_ -= kIntegrationStepSeconds;
        integrate();
    }
}

void CartPoleSimulator::integrate() {
    ++step_count_;
    sense();
    enforce_heartbeat_watchdog();
    update_mode_transitions();
    if (is_observer_active()) {
        update_observer();
    }
    const double voltage = slew_voltage(limit_voltage(commanded_voltage()));
    applied_voltage_volts_ = voltage;
    if (mode_ != PendulumMode::Idle) {
        is_jog_active_ = false;
        is_drive_active_ = false;
    }
    // Driven motor: back-EMF damping; driver off: gearbox drag; emergency stop: shorted brake.
    double damping = kMotorBackEmfDampingNewtonSecondsPerMeter;
    switch (mode_) {
    case PendulumMode::Idle:
        damping = is_idle_driver_active() ? kMotorBackEmfDampingNewtonSecondsPerMeter
                                          : kIdleDampingNewtonSecondsPerMeter;
        break;
    case PendulumMode::Fault:
        damping = kIdleDampingNewtonSecondsPerMeter;
        break;
    case PendulumMode::EmergencyStop:
        damping = kEmergencyStopDampingNewtonSecondsPerMeter;
        break;
    case PendulumMode::SwingUp:
    case PendulumMode::Stabilize:
        break;
    }
    advance_dynamics(voltage * kForcePerVoltNewtons, damping);
    check_rail_limits();
}

// Encoder samples plus the firmware's low-pass velocity estimates.
void CartPoleSimulator::sense() {
    measured_cart_position_meters_ = quantise_cart_position(cart_position_meters_);
    estimated_cart_velocity_meters_per_second_ +=
        kStepSeconds / kCartVelocityFilterSeconds *
        ((measured_cart_position_meters_ - previous_measured_cart_position_meters_) / kStepSeconds -
         estimated_cart_velocity_meters_per_second_);
    previous_measured_cart_position_meters_ = measured_cart_position_meters_;
    measured_angle_radians_ = quantise_rod_angle(rod_angle_radians_);
    const double raw_velocity =
        (measured_angle_radians_ - previous_measured_angle_radians_) / kStepSeconds;
    previous_measured_angle_radians_ = measured_angle_radians_;
    estimated_angular_velocity_radians_per_second_ +=
        kStepSeconds / kAngularVelocityFilterSeconds *
        (raw_velocity - estimated_angular_velocity_radians_per_second_);
}

// Motion stops (idle, driver off) when the heartbeat falls silent after it had started.
void CartPoleSimulator::enforce_heartbeat_watchdog() {
    if (!last_heartbeat_seconds_ ||
        elapsed_seconds() - *last_heartbeat_seconds_ <= kHeartbeatTimeoutSeconds) {
        return;
    }
    const bool is_moving = mode_ == PendulumMode::SwingUp || mode_ == PendulumMode::Stabilize ||
                           (mode_ == PendulumMode::Idle && is_idle_driver_active());
    if (is_moving) {
        enter_idle();
    }
}

void CartPoleSimulator::update_mode_transitions() {
    const double angle_degrees_absolute = measured_angle_degrees_absolute();
    if (mode_ == PendulumMode::SwingUp) {
        if (angle_degrees_absolute > kSwingCatchArmAngleDegrees) {
            is_catch_armed_ = true;
        }
        if (is_centring_) {
            update_centring();
        }
        if (is_low_energy_phase_) {
            count_bottom_crossings();
        }
        if (is_catch_armed_ && !is_low_energy_phase_ && can_catch(angle_degrees_absolute)) {
            enter_stabilize(0.0);
        }
    } else if (mode_ == PendulumMode::Stabilize && angle_degrees_absolute > kRodFallAngleDegrees) {
        mode_ = PendulumMode::Fault;
        fault_ = "rod_fell";
    }
}

// Counts passes through the hanging position; enough of them end the low-energy phase.
void CartPoleSimulator::count_bottom_crossings() {
    const double offset = wrap_radians(measured_angle_radians_ - std::numbers::pi);
    if (offset == 0.0 || std::abs(offset) > kBottomOffsetLimitRadians) {
        return;
    }
    if (previous_hanging_offset_sign_ != 0.0 && sign_of(offset) != previous_hanging_offset_sign_) {
        ++bottom_crossings_;
    }
    previous_hanging_offset_sign_ = sign_of(offset);
    if (bottom_crossings_ >= kSwingLowEnergyBottomCrossings) {
        is_low_energy_phase_ = false;
    }
}

// Ends the centring phase once the cart sits at 0 and the hanging rod has mostly settled.
void CartPoleSimulator::update_centring() {
    const bool is_centred =
        std::abs(measured_cart_position_meters_) < kCentringDoneDistanceMeters &&
        std::abs(estimated_cart_velocity_meters_per_second_) < kCentringDoneSpeedMetersPerSecond;
    centred_seconds_ = is_centred ? centred_seconds_ + kStepSeconds : 0.0;
    const bool is_rod_settled =
        std::abs(wrap_radians(measured_angle_radians_ - std::numbers::pi)) <
            kCentringSettledAngleRadians &&
        std::abs(estimated_angular_velocity_radians_per_second_) <
            kCentringSettledAngularVelocityRadiansPerSecond;
    if (is_centred && (is_rod_settled || centred_seconds_ > kCentringSettleTimeoutSeconds)) {
        is_centring_ = false;
        kick_direction_ = measured_cart_position_meters_ > 0.0 ? -1.0 : 1.0;
    }
}

bool CartPoleSimulator::can_catch(double angle_degrees_absolute) const {
    if (angle_degrees_absolute > kCatchAngleDegrees) {
        return false;
    }
    // Too fast or too close to a rail end: keep pumping and centring, the rod comes round again.
    if (std::abs(estimated_cart_velocity_meters_per_second_) > kCatchMaximumCartSpeedMetersPerSecond ||
        std::abs(measured_cart_position_meters_) > kCatchMaximumCartPositionMeters) {
        return false;
    }
    const double energy_ratio = rod_energy_error() / kEnergyGapJoules;
    return energy_ratio > kCatchEnergyLowestRatio && energy_ratio < kCatchEnergyHighestRatio;
}

// Rod energy relative to upright at rest (0 upright, -2 m g l hanging), from measurements.
double CartPoleSimulator::rod_energy_error() const {
    const double kinetic = kHalf * kPendulumInertiaKilogramMetersSquared *
                           estimated_angular_velocity_radians_per_second_ *
                           estimated_angular_velocity_radians_per_second_;
    const double potential = kGravityTorqueGain * (std::cos(measured_angle_radians_) - 1.0);
    return kinetic + potential;
}

// Motor voltage the active controller asks for (before the driver limit).
double CartPoleSimulator::commanded_voltage() {
    switch (mode_) {
    case PendulumMode::Idle:
        if (is_drive_active_) {
            return voltage_for_force(drive_force());
        }
        return is_jog_active_ ? voltage_for_force(position_control_force(target_meters_)) : 0.0;
    case PendulumMode::Fault:
    case PendulumMode::EmergencyStop:
        return 0.0;
    case PendulumMode::Stabilize:
        return stabilizer_voltage();
    case PendulumMode::SwingUp:
        return voltage_for_force(swing_up_force());
    }
    return 0.0;
}

// Voltage that makes the motor push the belt with the force at the current cart speed.
double CartPoleSimulator::voltage_for_force(double force_newtons) const {
    return (force_newtons + kMotorBackEmfDampingNewtonSecondsPerMeter *
                                estimated_cart_velocity_meters_per_second_) /
           kForcePerVoltNewtons;
}

// LQR on the measured state (output: motor voltage), with the target position ramped.
double CartPoleSimulator::stabilizer_voltage() {
    const LqrGains& gains = controller_design().lqr_gains;
    const double maximum_ramp_meters = kTargetRampMetersPerSecond * kStepSeconds;
    const double remaining_meters = target_meters_ - ramped_target_meters_;
    ramped_target_meters_ += std::clamp(remaining_meters, -maximum_ramp_meters, maximum_ramp_meters);

    const double position_error_meters = measured_cart_position_meters_ - ramped_target_meters_;
    const double feedback =
        -(gains[0] * position_error_meters + gains[1] * observer_state_[1] +
          gains[2] * observer_state_[2] + gains[3] * observer_state_[3]);
    // Cancel the estimated friction (voltage-equivalent disturbance acting on the cart).
    return feedback - observer_state_[4];
}

// Energy pumping (Astrom-Furuta) plus centring and a soft wall; the wanted cart acceleration is
// turned into a force with the model's inverse dynamics.
double CartPoleSimulator::swing_up_force() {
    if (is_centring_) {
        return position_control_force(0.0);
    }
    const double energy_target_ratio =
        is_low_energy_phase_ ? kSwingLowEnergyRatio : kSwingEnergyOvershootRatio;
    const double energy_deficit_ratio = std::clamp(
        energy_target_ratio - rod_energy_error() / kEnergyGapJoules,
        is_low_energy_phase_ ? kLowEnergyDeficitLowerLimit : 0.0, kEnergyDeficitUpperLimit);
    const double angle_radians = measured_angle_radians_;
    const double angular_velocity = estimated_angular_velocity_radians_per_second_;
    const double cart_velocity = estimated_cart_velocity_meters_per_second_;

    const bool is_near_hanging = std::abs(wrap_radians(angle_radians - std::numbers::pi)) <
                                 kHangingNearAngleRadians;
    const double wrapped_angle = wrap_radians(angle_radians);
    double acceleration{0.0};
    if (!is_catch_armed_ && std::abs(wrapped_angle) < kSwingFallKickAngleRadians) {
        // Rod is still near upright and must be let down: accelerate the cart away from its lean.
        const double fall_sign = wrapped_angle == 0.0 ? kick_direction_ : sign_of(wrapped_angle);
        acceleration = -fall_sign * kSwingFallKickAccelerationMetersPerSecondSquared;
    } else if (is_near_hanging &&
               std::abs(angular_velocity) < kSwingRestAngularVelocityRadiansPerSecond) {
        // Hanging at rest gives no pumping direction: kick toward the rail centre.
        acceleration = kick_direction_ * kSwingKickAccelerationMetersPerSecondSquared;
    } else if (is_catch_armed_ && !is_low_energy_phase_ &&
               std::abs(wrapped_angle) < kSwingApproachAngleRadians) {
        // Rod is close to upright: stop pumping and bring the cart to rest so the catch can happen.
        acceleration = -kSwingApproachBrakingGainPerSecond * cart_velocity;
    } else {
        const double pump_direction = std::clamp(
            angular_velocity * std::cos(angle_radians) / kSwingRestAngularVelocityRadiansPerSecond,
            -1.0, 1.0);
        const double pump_strength =
            std::clamp(kSwingEnergyGain * energy_deficit_ratio,
                       is_low_energy_phase_ ? kLowEnergyPumpLowerLimit : 0.0, 1.0);
        acceleration = -kSwingMaximumPumpAccelerationMetersPerSecondSquared * pump_strength *
                       pump_direction;
    }
    acceleration -= kSwingCentringStiffnessPerSecondSquared * measured_cart_position_meters_ +
                    kSwingCentringDampingPerSecond * cart_velocity;
    const double overshoot_meters =
        std::abs(measured_cart_position_meters_) - kSwingSoftWallStartMeters;
    if (overshoot_meters > 0.0) {
        acceleration -= kSwingSoftWallStiffnessPerSecondSquared * overshoot_meters *
                        sign_of(measured_cart_position_meters_);
        if (cart_velocity * sign_of(measured_cart_position_meters_) > 0.0) {
            acceleration -= kSwingSoftWallDampingPerSecond * cart_velocity;
        }
    }
    // Respect the motor top speed: speeding up fades out between the soft and the hard speed.
    if (acceleration * cart_velocity > 0.0) {
        const double fade = std::clamp(
            1.0 - (std::abs(cart_velocity) - kSwingSoftSpeedMetersPerSecond) /
                      (kSwingMaximumSpeedMetersPerSecond - kSwingSoftSpeedMetersPerSecond),
            0.0, 1.0);
        acceleration *= fade;
    }
    acceleration = std::clamp(acceleration, -kSwingMaximumAccelerationMetersPerSecondSquared,
                              kSwingMaximumAccelerationMetersPerSecondSquared);
    return force_for_acceleration(acceleration) + friction_compensation(acceleration);
}

// Force that cancels the cart friction (Coulomb in the wanted push direction, plus viscous).
double CartPoleSimulator::friction_compensation(double wanted_acceleration) const {
    return kCartCoulombFrictionNewtons *
               std::clamp(wanted_acceleration / kSwingFrictionBlendAccelerationMetersPerSecondSquared,
                          -1.0, 1.0) +
           kRailViscousFrictionNewtonSecondsPerMeter * estimated_cart_velocity_meters_per_second_;
}

// Gentle speed- and acceleration-limited position controller (jog and centring).
double CartPoleSimulator::position_control_force(double target_meters) const {
    const double error = target_meters - measured_cart_position_meters_;
    const double speed_limit = std::min(
        kGentleMaximumSpeedMetersPerSecond,
        std::min(std::sqrt(2.0 * kGentleBrakingAccelerationMetersPerSecondSquared * std::abs(error)),
                 kGentlePositionGainPerSecond * std::abs(error)));
    const double desired_speed = sign_of(error) * speed_limit;
    const double acceleration = std::clamp(
        kGentleSpeedGainPerSecond * (desired_speed - estimated_cart_velocity_meters_per_second_),
        -kGentleMaximumAccelerationMetersPerSecondSquared,
        kGentleMaximumAccelerationMetersPerSecondSquared);
    // Feed forward the rail friction so the cart does not stall short of the target.
    const double friction_feed_forward =
        kCartCoulombFrictionNewtons *
        std::clamp(error / kGentleFrictionFeedForwardMeters, -1.0, 1.0);
    return force_for_acceleration(acceleration) + friction_feed_forward;
}

// Direct drive in idle: follows the last drive velocity under the acceleration limit, fades
// toward a rail end, ramps to 0 when the lines stop and then holds the position.
double CartPoleSimulator::drive_force() {
    const double seconds_since_command = elapsed_seconds() - last_drive_command_seconds_;
    const bool is_dead_man_expired = seconds_since_command > kDriveDeadManTimeoutSeconds;
    const double wanted_velocity =
        is_dead_man_expired
            ? 0.0
            : drive_velocity_with_end_fade(drive_commanded_velocity_meters_per_second_,
                                           measured_cart_position_meters_);
    constexpr double kMaximumStep = kDriveAccelerationLimitMetersPerSecondSquared * kStepSeconds;
    const double ramp_step = std::clamp(wanted_velocity - drive_ramped_velocity_meters_per_second_,
                                        -kMaximumStep, kMaximumStep);
    drive_ramped_velocity_meters_per_second_ += ramp_step;
    if (wanted_velocity != 0.0) {
        is_drive_holding_ = false;
    }
    const bool is_settled =
        wanted_velocity == 0.0 && drive_ramped_velocity_meters_per_second_ == 0.0 &&
        std::abs(estimated_cart_velocity_meters_per_second_) < kDriveHoldEngageSpeedMetersPerSecond;
    if (is_settled && !is_drive_holding_) {
        is_drive_holding_ = true;
        drive_hold_position_meters_ = measured_cart_position_meters_;
    }
    if (is_drive_holding_) {
        return position_control_force(drive_hold_position_meters_);
    }
    // The ramp slope is fed forward, so the cart follows the ramp without a speed lag.
    const double acceleration = std::clamp(
        ramp_step / kStepSeconds +
            kGentleSpeedGainPerSecond *
                (drive_ramped_velocity_meters_per_second_ - estimated_cart_velocity_meters_per_second_),
        -kDriveControllerAccelerationLimitMetersPerSecondSquared,
        kDriveControllerAccelerationLimitMetersPerSecondSquared);
    const double friction_feed_forward =
        kCartCoulombFrictionNewtons *
        std::clamp(drive_ramped_velocity_meters_per_second_ / kDriveFrictionBlendSpeedMetersPerSecond,
                   -1.0, 1.0);
    return force_for_acceleration(acceleration) + friction_feed_forward;
}

// Force that yields this cart acceleration given the rod's reaction.
double CartPoleSimulator::force_for_acceleration(double acceleration) const {
    const double angle_radians = measured_angle_radians_;
    const double angular_velocity = estimated_angular_velocity_radians_per_second_;
    const double cosine = std::cos(angle_radians);
    const double sine = std::sin(angle_radians);
    const double rod_angular_acceleration =
        (kGravityTorqueGain * sine - kCouplingMass * cosine * acceleration) /
        kPendulumInertiaKilogramMetersSquared;
    return kTotalMassKilograms * acceleration +
           kCouplingMass *
               (cosine * rod_angular_acceleration - sine * angular_velocity * angular_velocity);
}

// BTS7960 driver: the PWM limit caps the motor voltage (the back-EMF then caps the speed).
double CartPoleSimulator::limit_voltage(double volts) {
    return std::clamp(volts, -kCommandedVoltageLimitVolts, kCommandedVoltageLimitVolts);
}

// PWM ramp: the driven voltage cannot jump (12 V in 25 ms); a disabled driver drops it at once.
double CartPoleSimulator::slew_voltage(double wanted_volts) {
    bool is_driver_enabled = true;
    switch (mode_) {
    case PendulumMode::Idle:
        is_driver_enabled = is_idle_driver_active();
        break;
    case PendulumMode::Fault:
    case PendulumMode::EmergencyStop:
        is_driver_enabled = false;
        break;
    case PendulumMode::SwingUp:
    case PendulumMode::Stabilize:
        break;
    }
    if (!is_driver_enabled) {
        slewed_voltage_volts_ = 0.0;
        return slewed_voltage_volts_;
    }
    constexpr double kMaximumStep = kVoltageSlewVoltsPerSecond * kStepSeconds;
    slewed_voltage_volts_ += std::clamp(wanted_volts - slewed_voltage_volts_, -kMaximumStep, kMaximumStep);
    return slewed_voltage_volts_;
}

// One RK4 step of the coupled cart-pole equations with friction.
void CartPoleSimulator::advance_dynamics(double drive_force_newtons, double extra_damping) {
    using State = std::array<double, 4>;
    const auto derivative = [drive_force_newtons, extra_damping](const State& state) {
        const double velocity = state[1];
        const double angle = state[2];
        const double angular_velocity = state[3];
        const double cart_friction =
            kCartCoulombFrictionNewtons * smooth_sign(velocity / kRailCoulombSmoothingMetersPerSecond) +
            (kRailViscousFrictionNewtonSecondsPerMeter + extra_damping) * velocity;
        const double pivot_torque =
            -kPivotViscousFrictionNewtonMeterSecondsPerRadian * angular_velocity -
            kPivotCoulombFrictionNewtonMeters *
                smooth_sign(angular_velocity / kPivotCoulombSmoothingRadiansPerSecond);
        const double cosine = std::cos(angle);
        const double sine = std::sin(angle);
        const double cart_force = drive_force_newtons - cart_friction +
                                  kCouplingMass * sine * angular_velocity * angular_velocity;
        const double rod_torque = kGravityTorqueGain * sine + pivot_torque;
        const double determinant = kTotalMassKilograms * kPendulumInertiaKilogramMetersSquared -
                                   kCouplingMass * cosine * kCouplingMass * cosine;
        const double cart_acceleration =
            (kPendulumInertiaKilogramMetersSquared * cart_force - kCouplingMass * cosine * rod_torque) /
            determinant;
        const double rod_acceleration =
            (kTotalMassKilograms * rod_torque - kCouplingMass * cosine * cart_force) / determinant;
        return State{velocity, cart_acceleration, angular_velocity, rod_acceleration};
    };
    const auto advanced = [](const State& state, const State& slope, double seconds) {
        State result{};
        for (std::size_t index = 0; index < result.size(); ++index) {
            result[index] = state[index] + slope[index] * seconds;
        }
        return result;
    };

    const State start{cart_position_meters_, cart_velocity_meters_per_second_, rod_angle_radians_,
                      rod_angular_velocity_radians_per_second_};
    const State first = derivative(start);
    const State second = derivative(advanced(start, first, kStepSeconds * kHalf));
    const State third = derivative(advanced(start, second, kStepSeconds * kHalf));
    const State fourth = derivative(advanced(start, third, kStepSeconds));
    const auto blended = [&](std::size_t index) {
        return (first[index] + kRungeKuttaWeight * second[index] + kRungeKuttaWeight * third[index] +
                fourth[index]) /
               kRungeKuttaDivisor;
    };
    cart_position_meters_ += blended(0) * kStepSeconds;
    cart_velocity_meters_per_second_ += blended(1) * kStepSeconds;
    rod_angle_radians_ += blended(2) * kStepSeconds;
    rod_angular_velocity_radians_per_second_ += blended(3) * kStepSeconds;
}

// Rubber bumper: inelastic stop. A hit during a run raises the matching limit fault.
void CartPoleSimulator::check_rail_limits() {
    if (cart_position_meters_ >= kLimitSwitchPositionMeters) {
        hit_limit(kLimitSwitchPositionMeters, "limit_switch_right");
    } else if (cart_position_meters_ <= -kLimitSwitchPositionMeters) {
        hit_limit(-kLimitSwitchPositionMeters, "limit_switch_left");
    }
}

void CartPoleSimulator::hit_limit(double limit_meters, const char* fault_name) {
    cart_position_meters_ = limit_meters;
    cart_velocity_meters_per_second_ = 0.0;
    if (mode_ != PendulumMode::EmergencyStop) {
        mode_ = PendulumMode::Fault;
        fault_ = fault_name;
    }
}
} // namespace pendulum::gui

#include "simulated_rig.h"

#include <algorithm>
#include <cmath>

extern "C" {
#include "lqr_gains.h"
#include "rig_constants.h"
}

namespace pendulum::firmware {

namespace {

constexpr float kGravity{LQR_GRAVITY_METERS_PER_SECOND_SQUARED};
// Rod assembly about the pivot, from the controller's rig numbers:
// rod acceleration = kRodFactor * (g sin(angle) - a cos(angle))
constexpr float kRodFactor{LQR_POLE_MASS_MOMENT_KILOGRAM_METERS
                           / LQR_POLE_INERTIA_ABOUT_PIVOT_KILOGRAM_SQUARE_METERS};
constexpr float kPivotDampingPerSecond{0.1F};

// Motor as in the team's simulation (src/models/simulation/env.py): the duty asks for a share of
// the stall force, and the DC motor torque-speed curve limits it at the current speed. A
// disabled driver lets the cart coast; enabled at duty 0 the shorted motor brakes it.
constexpr float kMaxForceNewtons{LQR_MAX_FORCE_NEWTONS};
constexpr float kNoLoadSpeedMetersPerSecond{0.67F};
constexpr float kTranslatingMassKilograms{LQR_TOTAL_TRANSLATING_MASS_KILOGRAMS};
constexpr float kDryFrictionNewtons{LQR_CART_DRY_FRICTION_NEWTONS};
constexpr float kViscousFrictionNewtonSecondsPerMeter{LQR_CART_VISCOUS_FRICTION_NEWTON_SECONDS_PER_METER};
constexpr float kStandstillMetersPerSecond{0.002F};
constexpr float kLimitSwitchMeters{0.42F};

constexpr int kSubsteps{5};

} // namespace

void SimulatedRig::advance(const MotorCommand& command, float period_seconds) {
    const float step_seconds = period_seconds / static_cast<float>(kSubsteps);
    for (int index{0}; index < kSubsteps; ++index) {
        step(command, step_seconds);
    }
}

void SimulatedRig::step(const MotorCommand& command, float step_seconds) {
    const float velocity = cart_velocity_meters_per_second_;
    float motor_force{0.0F};
    const float speed_fraction = velocity / kNoLoadSpeedMetersPerSecond;
    if (command.is_driver_enabled && command.duty_ratio == 0.0F) {
        motor_force = -kMaxForceNewtons * speed_fraction;
    } else if (command.is_driver_enabled) {
        const float duty = std::clamp(command.duty_ratio, -1.0F, 1.0F);
        motor_force = std::clamp(kMaxForceNewtons * duty, -kMaxForceNewtons * (1.0F + speed_fraction),
                                 kMaxForceNewtons * (1.0F - speed_fraction));
    }
    float friction_force = kViscousFrictionNewtonSecondsPerMeter * velocity;
    if (std::fabs(velocity) > kStandstillMetersPerSecond) {
        friction_force += std::copysign(kDryFrictionNewtons, velocity);
    } else if (std::fabs(motor_force) <= kDryFrictionNewtons) {
        // Static friction holds the cart
        cart_velocity_meters_per_second_ = 0.0F;
        motor_force = 0.0F;
        friction_force = 0.0F;
    } else {
        friction_force += std::copysign(kDryFrictionNewtons, motor_force);
    }
    const float acceleration = (motor_force - friction_force) / kTranslatingMassKilograms;

    const float rod_acceleration =
        kRodFactor * (kGravity * std::sin(rod_angle_radians_) - acceleration * std::cos(rod_angle_radians_))
        - kPivotDampingPerSecond * rod_angular_velocity_radians_per_second_;

    cart_velocity_meters_per_second_ += acceleration * step_seconds;
    cart_position_meters_ += cart_velocity_meters_per_second_ * step_seconds;
    rod_angular_velocity_radians_per_second_ += rod_acceleration * step_seconds;
    rod_angle_radians_ += rod_angular_velocity_radians_per_second_ * step_seconds;

    // Rubber stops at the rail ends
    if (std::fabs(cart_position_meters_) >= kLimitSwitchMeters) {
        cart_position_meters_ = std::copysign(kLimitSwitchMeters, cart_position_meters_);
        cart_velocity_meters_per_second_ = 0.0F;
    }
}

std::int32_t SimulatedRig::cart_counts() const {
    return static_cast<std::int32_t>(
        std::lround(cart_position_meters_ / RIG_CART_POSITION_RESOLUTION_METERS));
}

std::int32_t SimulatedRig::pendulum_counts() const {
    return static_cast<std::int32_t>(
        std::lround(rod_angle_radians_ / RIG_POLE_ANGLE_RESOLUTION_RADIANS));
}

LimitSwitchState SimulatedRig::limit_switches() const {
    return LimitSwitchState{cart_position_meters_ <= -kLimitSwitchMeters,
                            cart_position_meters_ >= kLimitSwitchMeters};
}

} // namespace pendulum::firmware

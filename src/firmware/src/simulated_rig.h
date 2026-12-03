#pragma once

#include <cstdint>

#include "rig_supervisor.h"

namespace pendulum::firmware {

// Cart-pole model that stands in for the encoders and the motor when the rig is not connected
// (build environment esp32dev-sim). The motor command moves the cart, the cart swings the rod,
// and the model reports encoder counts and limit switches as the hardware would.
class SimulatedRig final {
public:
    // One control period with the motor command of the previous period
    void advance(const MotorCommand& command, float period_seconds);

    // Counts as the estimator expects them: cart 0 at the centre, rod 0 upright
    [[nodiscard]] std::int32_t cart_counts() const;
    [[nodiscard]] std::int32_t pendulum_counts() const;
    [[nodiscard]] LimitSwitchState limit_switches() const;

private:
    void step(const MotorCommand& command, float step_seconds);

    float cart_position_meters_{0.0F};
    float cart_velocity_meters_per_second_{0.0F};
    // Hanging, a little off so the rod swings when the cart moves
    float rod_angle_radians_{3.12F};
    float rod_angular_velocity_radians_per_second_{0.0F};
};

} // namespace pendulum::firmware

#include "pendulum_state_estimator.h"

#include "rig_constants.h"

void pendulum_state_estimator_reset(PendulumStateEstimator *estimator)
{
    estimator->has_previous_counts = 0;
    estimator->previous_cart_counts = 0;
    estimator->previous_pole_counts = 0;
    estimator->state.cart_position_meters = 0.0f;
    estimator->state.cart_velocity_meters_per_second = 0.0f;
    estimator->state.pole_angle_radians = 0.0f;
    estimator->state.pole_angular_velocity_radians_per_second = 0.0f;
}

PendulumState pendulum_state_estimator_update(PendulumStateEstimator *estimator,
                                              int32_t cart_counts, int32_t pole_counts)
{
    PendulumState *state = &estimator->state;
    if (estimator->has_previous_counts) {
        /* Count differences are exact integers; scale them once, as the simulation does. */
        const float raw_cart_velocity_meters_per_second =
            (float)(cart_counts - estimator->previous_cart_counts)
            * RIG_CART_POSITION_RESOLUTION_METERS / RIG_CONTROL_PERIOD_SECONDS;
        const float raw_pole_velocity_radians_per_second =
            (float)(pole_counts - estimator->previous_pole_counts)
            * RIG_POLE_ANGLE_RESOLUTION_RADIANS / RIG_CONTROL_PERIOD_SECONDS;
        state->cart_velocity_meters_per_second +=
            RIG_VELOCITY_FILTER_SMOOTHING
            * (raw_cart_velocity_meters_per_second - state->cart_velocity_meters_per_second);
        state->pole_angular_velocity_radians_per_second +=
            RIG_VELOCITY_FILTER_SMOOTHING
            * (raw_pole_velocity_radians_per_second
               - state->pole_angular_velocity_radians_per_second);
    } else {
        state->cart_velocity_meters_per_second = 0.0f;
        state->pole_angular_velocity_radians_per_second = 0.0f;
    }
    state->cart_position_meters = (float)cart_counts * RIG_CART_POSITION_RESOLUTION_METERS;
    state->pole_angle_radians = (float)pole_counts * RIG_POLE_ANGLE_RESOLUTION_RADIANS;
    estimator->previous_cart_counts = cart_counts;
    estimator->previous_pole_counts = pole_counts;
    estimator->has_previous_counts = 1;
    return *state;
}

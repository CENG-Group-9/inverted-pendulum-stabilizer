#include "lqr_controller.h"

#include <math.h>

static const float kPi = 3.14159265358979f;
static const float kTargetCartPositionMeters = 0.0f;
static const float kLqrPlantGains[5] = {
    LQR_CART_POSITION_NEWTONS_PER_METER,
    LQR_CART_VELOCITY_NEWTONS_PER_METER_PER_SECOND,
    LQR_POLE_ANGLE_NEWTONS_PER_RADIAN,
    LQR_POLE_ANGULAR_VELOCITY_NEWTONS_PER_RADIAN_PER_SECOND,
    LQR_CART_POSITION_INTEGRAL_NEWTONS_PER_METER_SECOND,
};
static const float kPreviousForceGains[LQR_LATENCY_CONTROL_PERIODS] = {
    LQR_PREVIOUS_FORCE_1_NEWTONS_PER_NEWTON,
    LQR_PREVIOUS_FORCE_2_NEWTONS_PER_NEWTON,
};

static float clamp_symmetric(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

/* Angle in [-pi, pi) with Python modulo semantics (result takes the sign of the divisor).
 * float32 wrap may differ from Python at exactly +-pi or after many turns (negligible). */
static float wrap_angle_radians(float angle_radians)
{
    float shifted = fmodf(angle_radians + kPi, 2.0f * kPi);
    if (shifted < 0.0f) {
        shifted += 2.0f * kPi;
    }
    return shifted - kPi;
}

/* The cart must reach the speed that puts the pole on its stable manifold, and land inside
 * the travel while doing so. */
static int can_catch(const PendulumState *measured_state, float wrapped_angle_radians,
                     float position_error_meters)
{
    const float cart_speed_meters_per_second = measured_state->cart_velocity_meters_per_second;
    const float manifold_distance_radians_per_second =
        measured_state->pole_angular_velocity_radians_per_second
        + LQR_CATCH_MANIFOLD_RATE_PER_SECOND * wrapped_angle_radians;
    const float needed_cart_speed_meters_per_second =
        cart_speed_meters_per_second
        + LQR_POLE_EFFECTIVE_LENGTH_METERS * manifold_distance_radians_per_second;
    const float landing_position_meters =
        position_error_meters
        + needed_cart_speed_meters_per_second / LQR_CATCH_MANIFOLD_RATE_PER_SECOND;
    return fabsf(wrapped_angle_radians) <= LQR_SWITCH_TO_LQR_ANGLE_RADIANS
           && fabsf(needed_cart_speed_meters_per_second)
                  < LQR_CATCH_SPEED_FRACTION * LQR_MOTOR_NO_LOAD_CART_SPEED_METERS_PER_SECOND
           && fabsf(landing_position_meters)
                  < LQR_CATCH_TRAVEL_FRACTION * LQR_CART_TRAVEL_LIMIT_METERS;
}

/* Feedback force of the LQR phase; the position integral is the value from before this step. */
static float lqr_force_newtons(const LqrControllerState *controller,
                               const PendulumState *measured_state,
                               float wrapped_angle_radians, float position_error_meters)
{
    float feedback_sum = kLqrPlantGains[0] * position_error_meters
                         + kLqrPlantGains[1] * measured_state->cart_velocity_meters_per_second
                         + kLqrPlantGains[2] * wrapped_angle_radians
                         + kLqrPlantGains[3]
                               * measured_state->pole_angular_velocity_radians_per_second
                         + kLqrPlantGains[4] * controller->position_integral_meter_seconds;
    int queue_index;
    for (queue_index = 0; queue_index < LQR_LATENCY_CONTROL_PERIODS; ++queue_index) {
        feedback_sum += kPreviousForceGains[queue_index]
                        * controller->previous_forces_newtons[queue_index];
    }
    return -feedback_sum;
}

/* Force that tracks the cart speed reference of the energy pump. */
static float swing_up_force_newtons(const PendulumState *measured_state,
                                    float wrapped_angle_radians, float position_error_meters)
{
    const float pole_angular_velocity_radians_per_second =
        measured_state->pole_angular_velocity_radians_per_second;
    const float potential_energy_scale =
        LQR_POLE_MASS_MOMENT_KILOGRAM_METERS * LQR_GRAVITY_METERS_PER_SECOND_SQUARED;
    const float cosine = cosf(wrapped_angle_radians);
    const float normalized_energy =
        (0.5f * LQR_POLE_INERTIA_ABOUT_PIVOT_KILOGRAM_SQUARE_METERS
             * pole_angular_velocity_radians_per_second * pole_angular_velocity_radians_per_second
         + potential_energy_scale * (cosine - 1.0f))
        / potential_energy_scale;
    const int is_hanging_still =
        fabsf(pole_angular_velocity_radians_per_second)
            < LQR_SWING_UP_STILL_ANGULAR_SPEED_RADIANS_PER_SECOND
        && fabsf(wrapped_angle_radians) > LQR_SWING_UP_STILL_ANGLE_RADIANS;
    float reference_speed_meters_per_second;
    if (is_hanging_still) {
        reference_speed_meters_per_second =
            (measured_state->cart_position_meters > 0.0f ? -1.0f : 1.0f) * 0.5f
            * LQR_SWING_UP_SPEED_LIMIT_METERS_PER_SECOND;
    } else {
        const float pump_direction =
            sinf(wrapped_angle_radians)
            + LQR_SWING_UP_ANGULAR_VELOCITY_LEAD_SECONDS
                  * pole_angular_velocity_radians_per_second * cosine;
        reference_speed_meters_per_second = clamp_symmetric(
            LQR_SWING_UP_ENERGY_SPEED_GAIN_METERS_PER_SECOND
                    * (normalized_energy - LQR_SWING_UP_ENERGY_TARGET) * pump_direction
                - LQR_SWING_UP_CENTERING_GAIN_PER_SECOND * position_error_meters,
            LQR_SWING_UP_SPEED_LIMIT_METERS_PER_SECOND);
    }
    return LQR_TOTAL_TRANSLATING_MASS_KILOGRAMS * LQR_SWING_UP_SPEED_TRACKING_GAIN_PER_SECOND
           * (reference_speed_meters_per_second - measured_state->cart_velocity_meters_per_second);
}

/* Newest first: the oldest entry is dropped, the design force enters at index 0. */
static void push_previous_force(LqrControllerState *controller, float design_force_newtons)
{
    int queue_index;
    for (queue_index = LQR_LATENCY_CONTROL_PERIODS - 1; queue_index > 0; --queue_index) {
        controller->previous_forces_newtons[queue_index] =
            controller->previous_forces_newtons[queue_index - 1];
    }
    controller->previous_forces_newtons[0] = design_force_newtons;
}

/* Returns 1 and the full braking force when the cart heads for the rail end too fast. */
static int rail_guard_force_newtons(const PendulumState *measured_state, float *force_newtons)
{
    const float position_meters = measured_state->cart_position_meters;
    const float speed_meters_per_second = measured_state->cart_velocity_meters_per_second;
    const float stopping_distance_meters =
        speed_meters_per_second * speed_meters_per_second
            / (2.0f * LQR_RAIL_GUARD_BRAKING_DECELERATION_METERS_PER_SECOND_SQUARED)
        + fabsf(speed_meters_per_second) * LQR_RAIL_GUARD_REACTION_TIME_SECONDS;
    if (position_meters * speed_meters_per_second > 0.0f
        && fabsf(position_meters) + stopping_distance_meters > LQR_RAIL_GUARD_POSITION_METERS) {
        *force_newtons = -copysignf(LQR_MAX_FORCE_NEWTONS, speed_meters_per_second);
        return 1;
    }
    return 0;
}

/* Feed forward the cart friction; near standstill follow the requested push. */
static float friction_compensation_newtons(const PendulumState *measured_state,
                                           float design_force_newtons)
{
    const float cart_speed_meters_per_second = measured_state->cart_velocity_meters_per_second;
    float direction_ramp;
    if (fabsf(cart_speed_meters_per_second) >= LQR_FRICTION_COMPENSATION_SPEED_METERS_PER_SECOND) {
        direction_ramp = copysignf(1.0f, cart_speed_meters_per_second);
    } else {
        direction_ramp = clamp_symmetric(
            design_force_newtons / LQR_FRICTION_COMPENSATION_FORCE_RAMP_NEWTONS, 1.0f);
    }
    return LQR_FRICTION_COMPENSATION_FRACTION
           * (LQR_CART_DRY_FRICTION_NEWTONS * direction_ramp
              + LQR_CART_VISCOUS_FRICTION_NEWTON_SECONDS_PER_METER * cart_speed_meters_per_second);
}

void lqr_controller_reset(LqrControllerState *controller)
{
    int queue_index;
    controller->is_lqr_active = 0;
    controller->position_integral_meter_seconds = 0.0f;
    for (queue_index = 0; queue_index < LQR_LATENCY_CONTROL_PERIODS; ++queue_index) {
        controller->previous_forces_newtons[queue_index] = 0.0f;
    }
}

float lqr_controller_step(LqrControllerState *controller, const PendulumState *measured_state)
{
    const float target_cart_position_meters =
        clamp_symmetric(kTargetCartPositionMeters, LQR_CART_TRAVEL_LIMIT_METERS);
    const float wrapped_angle_radians = wrap_angle_radians(measured_state->pole_angle_radians);
    const float position_error_meters =
        measured_state->cart_position_meters - target_cart_position_meters;
    float raw_force_newtons;
    float design_force_newtons;
    float force_newtons;
    float command;
    float guard_force_newtons;

    if (rail_guard_force_newtons(measured_state, &guard_force_newtons)) {
        controller->is_lqr_active = 0;
        push_previous_force(controller, guard_force_newtons);
        return clamp_symmetric(guard_force_newtons / LQR_MAX_FORCE_NEWTONS, 1.0f);
    }

    if (controller->is_lqr_active) {
        if (fabsf(wrapped_angle_radians) > LQR_SWITCH_TO_SWING_UP_ANGLE_RADIANS) {
            controller->is_lqr_active = 0;
        }
    } else if (can_catch(measured_state, wrapped_angle_radians, position_error_meters)) {
        controller->is_lqr_active = 1;
        controller->position_integral_meter_seconds = 0.0f;
    }

    if (controller->is_lqr_active) {
        raw_force_newtons = lqr_force_newtons(controller, measured_state, wrapped_angle_radians,
                                              position_error_meters);
        controller->position_integral_meter_seconds = clamp_symmetric(
            controller->position_integral_meter_seconds
                + position_error_meters / LQR_CONTROL_FREQUENCY_HERTZ,
            LQR_CART_POSITION_INTEGRAL_LIMIT_METER_SECONDS);
    } else {
        raw_force_newtons =
            swing_up_force_newtons(measured_state, wrapped_angle_radians, position_error_meters);
    }
    design_force_newtons = clamp_symmetric(raw_force_newtons, LQR_MAX_FORCE_NEWTONS);

    push_previous_force(controller, design_force_newtons);

    force_newtons = clamp_symmetric(
        design_force_newtons + friction_compensation_newtons(measured_state, design_force_newtons),
        LQR_MAX_FORCE_NEWTONS);
    command = force_newtons / LQR_MAX_FORCE_NEWTONS;
    if (LQR_DEAD_ZONE_COMPENSATION_DUTY > 0.0f) {
        command += LQR_DEAD_ZONE_COMPENSATION_DUTY
                   * clamp_symmetric(command / LQR_DEAD_ZONE_COMPENSATION_DUTY, 1.0f);
    }
    return clamp_symmetric(command, 1.0f);
}

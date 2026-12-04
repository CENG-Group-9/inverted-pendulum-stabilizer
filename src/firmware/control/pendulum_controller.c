#include "pendulum_controller.h"

#include <math.h>

void pendulum_controller_init(PendulumController *controller)
{
    controller->mode = PENDULUM_MODE_STOP;
    controller->is_travel_cut_latched = 0;
    lqr_controller_reset(&controller->lqr);
    rl_controller_reset(&controller->rl);
}

static void select_mode(PendulumController *controller, PendulumMode mode)
{
    if (mode == controller->mode) {
        return;
    }
    controller->mode = mode;
    controller->is_travel_cut_latched = 0;
    if (mode == PENDULUM_MODE_LQR) {
        lqr_controller_reset(&controller->lqr);
    } else if (mode == PENDULUM_MODE_RL) {
        rl_controller_reset(&controller->rl);
    }
}

float pendulum_controller_step(PendulumController *controller, PendulumMode mode,
                               const PendulumState *measured_state)
{
    float command = 0.0f;
    select_mode(controller, mode);
    if (mode == PENDULUM_MODE_LQR) {
        command = lqr_controller_step(&controller->lqr, measured_state);
    } else if (mode == PENDULUM_MODE_RL) {
        command = rl_controller_step(&controller->rl, measured_state->cart_position_meters,
                                     measured_state->pole_angle_radians,
                                     measured_state->cart_velocity_meters_per_second,
                                     measured_state->pole_angular_velocity_radians_per_second);
    }
    if (!(fabsf(measured_state->cart_position_meters) <= PENDULUM_TRAVEL_LIMIT_METERS)) {
        controller->is_travel_cut_latched = 1;
    }
    if (controller->is_travel_cut_latched || !isfinite(command)) {
        return 0.0f;
    }
    return command;
}

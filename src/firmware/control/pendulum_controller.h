/* One control interface for the cart-pole firmware: STOP, LQR or RL. C99, no allocation, float32.
 * Include paths, relative to src/ (generated headers are used in place, never copied):
 *   -I models/lqr   lqr_gains.h and rig_constants.h
 *   -I models/rl    rl_policy.h
 * Link with -lm. Call pendulum_controller_step every RIG_CONTROL_PERIOD_SECONDS. */
#ifndef PENDULUM_CONTROLLER_H
#define PENDULUM_CONTROLLER_H

#include "lqr_controller.h"
#include "pendulum_state_estimator.h"
#include "rig_constants.h"
#include "rl_policy.h"

/* Travel beyond which the command is cut to zero (simulation limit). Hardware limit switches are a
 * separate, independent safety layer; this cut is a last software guard. */
#define PENDULUM_TRAVEL_LIMIT_METERS RIG_CART_TRAVEL_LIMIT_METERS

typedef enum {
    PENDULUM_MODE_STOP = 0,
    PENDULUM_MODE_LQR = 1,
    PENDULUM_MODE_RL = 2
} PendulumMode;

typedef struct {
    PendulumMode mode;
    LqrControllerState lqr;
    RlControllerState rl;
    int is_travel_cut_latched;
} PendulumController;

/* Start in STOP with both controllers reset. */
void pendulum_controller_init(PendulumController *controller);

/* Motor command in [-1, 1]; STOP returns 0. A mode change resets the new controller and the travel
 * cut. Beyond the travel limit (or NaN position) the command is 0 until the mode changes. */
float pendulum_controller_step(PendulumController *controller, PendulumMode mode,
                               const PendulumState *measured_state);

#endif /* PENDULUM_CONTROLLER_H */

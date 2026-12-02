/* C port of lqr.lqr.LqrSwingUpController (algorithm: lqr_gains.h). */
#ifndef LQR_CONTROLLER_H
#define LQR_CONTROLLER_H

#include "lqr_gains.h"
#include "pendulum_state_estimator.h"

#if LQR_LATENCY_CONTROL_PERIODS != 2
#error "lqr_controller.c is written for two commands in flight; extend it to change the latency"
#endif

typedef struct {
    int is_lqr_active;
    float position_integral_meter_seconds;
    /* Design forces of the last periods, newest first. */
    float previous_forces_newtons[LQR_LATENCY_CONTROL_PERIODS];
} LqrControllerState;

/* Call at the start of every episode. */
void lqr_controller_reset(LqrControllerState *controller);

/* One period, cart target at the centre; command in [-1, 1] (+1 = LQR_MAX_FORCE_NEWTONS). */
float lqr_controller_step(LqrControllerState *controller, const PendulumState *measured_state);

#endif /* LQR_CONTROLLER_H */

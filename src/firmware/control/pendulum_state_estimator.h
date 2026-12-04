/* Measured state of the cart-pole from raw encoder counts. C99, no allocation, float32.
 * Includes rig_constants.h (generated in src/models/lqr, see pendulum_controller.h). */
#ifndef PENDULUM_STATE_ESTIMATOR_H
#define PENDULUM_STATE_ESTIMATOR_H

#include <stdint.h>

/* SI units. Pole angle 0 is upright, pi is hanging; positive pushes toward positive position. */
typedef struct {
    float cart_position_meters;
    float cart_velocity_meters_per_second;
    float pole_angle_radians;
    float pole_angular_velocity_radians_per_second;
} PendulumState;

typedef struct {
    int has_previous_counts;
    int32_t previous_cart_counts;
    int32_t previous_pole_counts;
    PendulumState state;
} PendulumStateEstimator;

/* Call at the start of every episode; the next update is the first sample. */
void pendulum_state_estimator_reset(PendulumStateEstimator *estimator);

/* Counts must be extended (non-wrapping) int32 values; accumulate a 16-bit hardware counter first.
 * One control period with the raw counts (cart: 0 at track centre; pole: 0 upright).
 * The first sample after a reset reports zero velocities. Returns the measured state. */
PendulumState pendulum_state_estimator_update(PendulumStateEstimator *estimator,
                                              int32_t cart_counts, int32_t pole_counts);

#endif /* PENDULUM_STATE_ESTIMATOR_H */

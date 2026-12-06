#include "controllers/state_feedback_controller.h"

#include <cmath>

namespace pendulum::firmware {

StateFeedbackController::StateFeedbackController(const Gains& gains) : gains_{gains} {}

float StateFeedbackController::compute_duty_ratio(const PlantState& state) {
    const float feedback{gains_[0] * state.cart_shaft_position_radians +
                         gains_[1] * state.cart_shaft_speed_radians_per_second +
                         gains_[2] * state.pendulum_angle_radians +
                         gains_[3] * state.pendulum_speed_radians_per_second};
    // Geçersiz sayı gelirse güvenli taraf motoru durdurmaktır
    return std::isfinite(feedback) ? -feedback : 0.0F;
}

void StateFeedbackController::reset() {}

} // namespace pendulum::firmware

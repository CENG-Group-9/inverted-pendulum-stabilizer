#include "controllers/sweep_controller.h"

#include <algorithm>
#include <cmath>

namespace pendulum::firmware {

namespace {

// Geçersiz ya da negatif yapılandırma, güvenli taraf olan "hareket yok" değerine çekilir
SweepConfig sanitize_config(const SweepConfig& config) {
    const float duty_ratio{std::isfinite(config.duty_ratio) ? std::clamp(std::abs(config.duty_ratio), 0.0F, 1.0F) : 0.0F};
    const float turnaround{std::isfinite(config.turnaround_position_radians) && config.turnaround_position_radians > 0.0F
                               ? config.turnaround_position_radians
                               : 0.0F};
    return SweepConfig{duty_ratio, turnaround};
}

} // namespace

SweepController::SweepController(const SweepConfig& config) : config_{sanitize_config(config)} {}

float SweepController::compute_duty_ratio(const PlantState& state) {
    const float position{state.cart_shaft_position_radians};
    // Konum bilinmiyorsa ya da dönüş konumu tanımsızsa motor durur
    if (!std::isfinite(position) || config_.turnaround_position_radians <= 0.0F) {
        return 0.0F;
    }

    if (direction_ > 0.0F && position >= config_.turnaround_position_radians) {
        direction_ = -1.0F;
    } else if (direction_ < 0.0F && position <= -config_.turnaround_position_radians) {
        direction_ = 1.0F;
    }
    return direction_ * config_.duty_ratio;
}

void SweepController::reset() {
    direction_ = 1.0F;
}

} // namespace pendulum::firmware

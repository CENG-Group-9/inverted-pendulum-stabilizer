#include "controllers.h"

#include <algorithm>
#include <cmath>

// ==== StateFeedbackController (LQR) ====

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

// ==== JogController ====

namespace pendulum::firmware {

namespace {

// Geçersiz yapılandırma güvenli taraf olan "hareket yok" değerine çekilir
JogConfig sanitize_config(const JogConfig& config) {
    const auto clamp_ratio = [](float value) { return std::isfinite(value) ? std::clamp(value, 0.0F, 1.0F) : 0.0F; };
    const float min_duty{clamp_ratio(config.min_duty_ratio)};
    const float max_duty{std::max(clamp_ratio(config.max_duty_ratio), min_duty)};
    const float step{clamp_ratio(config.duty_step_ratio)};
    const float limit{std::isfinite(config.travel_limit_radians) && config.travel_limit_radians > 0.0F
                          ? config.travel_limit_radians
                          : 0.0F};
    const float taper{std::isfinite(config.taper_radians) && config.taper_radians > 0.0F ? config.taper_radians : 0.0F};
    const float hold_timeout{std::isfinite(config.hold_timeout_seconds) && config.hold_timeout_seconds > 0.0F
                                 ? config.hold_timeout_seconds
                                 : 0.0F};
    return JogConfig{min_duty, max_duty, step, limit, taper, hold_timeout, config.is_travel_limited};
}

} // namespace

JogController::JogController(const JogConfig& config)
    : config_{sanitize_config(config)}, duty_ratio_{config_.min_duty_ratio} {}

float JogController::compute_duty_ratio(const PlantState& state) {
    const float position{state.cart_shaft_position_radians};
    if (direction_ == 0.0F || !std::isfinite(position)) {
        return 0.0F;
    }
    // Konum sınırı kapalıysa sadece seçili hız uygulanır
    if (!config_.is_travel_limited) {
        return direction_ * duty_ratio_;
    }
    if (config_.travel_limit_radians <= 0.0F) {
        return 0.0F;
    }

    // Gidilen yöndeki sınıra kalan mesafe; negatifse sınır aşılmıştır
    const float remaining_radians{direction_ > 0.0F ? config_.travel_limit_radians - position
                                                    : config_.travel_limit_radians + position};
    const float taper_scale{config_.taper_radians > 0.0F ? std::clamp(remaining_radians / config_.taper_radians, 0.0F, 1.0F)
                                                         : (remaining_radians > 0.0F ? 1.0F : 0.0F)};
    return direction_ * duty_ratio_ * taper_scale;
}

void JogController::reset() {
    direction_ = 0.0F;
    seconds_since_direction_command_ = 0.0F;
    duty_ratio_ = config_.min_duty_ratio;
}

void JogController::on_operator_command(OperatorCommand command) {
    switch (command) {
    case OperatorCommand::JogRight:
        direction_ = 1.0F;
        seconds_since_direction_command_ = 0.0F;
        break;
    case OperatorCommand::JogLeft:
        direction_ = -1.0F;
        seconds_since_direction_command_ = 0.0F;
        break;
    case OperatorCommand::SpeedUp:
        duty_ratio_ = std::min(duty_ratio_ + config_.duty_step_ratio, config_.max_duty_ratio);
        break;
    case OperatorCommand::SpeedDown:
        duty_ratio_ = std::max(duty_ratio_ - config_.duty_step_ratio, config_.min_duty_ratio);
        break;
    default:
        break;
    }
}

void JogController::advance_time(float elapsed_seconds) {
    if (direction_ == 0.0F) {
        return;
    }
    // Geçersiz ya da negatif süre sayacı ilerletmez
    seconds_since_direction_command_ += elapsed_seconds > 0.0F ? elapsed_seconds : 0.0F;
    // Tuş bırakıldı: yön komutu yenilenmediği için motor durur
    if (seconds_since_direction_command_ > config_.hold_timeout_seconds) {
        direction_ = 0.0F;
    }
}

float JogController::duty_ratio() const {
    return duty_ratio_;
}

float JogController::speed_setting_ratio() const {
    return duty_ratio_;
}

} // namespace pendulum::firmware

// ==== SweepController ====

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

#include "motor_control.h"

#include <algorithm>
#include <cmath>

// ==== DutyLimiter ====

namespace pendulum::firmware {

namespace {

// Geçersiz veya negatif sınır, güvenli taraf olan "hareket yok" değerine çekilir
DutyLimits sanitize_limits(const DutyLimits& limits) {
    const float max_ratio{std::isnan(limits.max_duty_ratio) ? 0.0F : std::clamp(limits.max_duty_ratio, 0.0F, 1.0F)};
    const float max_change{limits.max_duty_change_per_second > 0.0F ? limits.max_duty_change_per_second : 0.0F};
    return DutyLimits{max_ratio, max_change};
}

} // namespace

DutyLimiter::DutyLimiter(const DutyLimits& limits) : limits_{sanitize_limits(limits)} {}

void DutyLimiter::set_target(float target_duty_ratio) {
    target_duty_ratio_ = std::isnan(target_duty_ratio)
                             ? 0.0F
                             : std::clamp(target_duty_ratio, -limits_.max_duty_ratio, limits_.max_duty_ratio);
}

float DutyLimiter::step(float elapsed_seconds) {
    // Geçersiz veya negatif süre gelirse duty değişmez
    const float safe_elapsed_seconds{elapsed_seconds > 0.0F ? elapsed_seconds : 0.0F};
    const float max_step{limits_.max_duty_change_per_second * safe_elapsed_seconds};
    const float requested_step{target_duty_ratio_ - current_duty_ratio_};

    current_duty_ratio_ += std::clamp(requested_step, -max_step, max_step);
    return current_duty_ratio_;
}

void DutyLimiter::reset() {
    target_duty_ratio_ = 0.0F;
    current_duty_ratio_ = 0.0F;
}

float DutyLimiter::current_duty_ratio() const {
    return current_duty_ratio_;
}

float DutyLimiter::target_duty_ratio() const {
    return target_duty_ratio_;
}

} // namespace pendulum::firmware

// ==== MotorCommandGate ====

namespace pendulum::firmware {

namespace {

constexpr MotorCommand kMotorOff{false, 0.0F};

} // namespace

MotorCommandGate::MotorCommandGate(float sample_timeout_seconds) : sample_timeout_seconds_{sample_timeout_seconds} {}

MotorCommand MotorCommandGate::on_sample(bool is_motor_enabled, float target_duty_ratio) {
    has_sample_ = true;
    seconds_since_sample_ = 0.0F;
    // Geçersiz sayı gelirse güvenli taraf motoru kapatmaktır
    if (!is_motor_enabled || !std::isfinite(target_duty_ratio)) {
        last_command_ = kMotorOff;
    } else {
        last_command_ = MotorCommand{true, target_duty_ratio};
    }
    return last_command_;
}

MotorCommand MotorCommandGate::on_elapsed(float elapsed_seconds) {
    if (std::isfinite(elapsed_seconds) && elapsed_seconds > 0.0F) {
        seconds_since_sample_ += elapsed_seconds;
    }
    if (has_timed_out()) {
        last_command_ = kMotorOff;
    }
    return last_command_;
}

bool MotorCommandGate::has_timed_out() const {
    return !has_sample_ || !(seconds_since_sample_ <= sample_timeout_seconds_);
}

} // namespace pendulum::firmware

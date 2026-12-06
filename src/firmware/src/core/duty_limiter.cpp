#include "core/duty_limiter.h"

#include <algorithm>
#include <cmath>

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

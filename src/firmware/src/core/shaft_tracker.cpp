#include "core/shaft_tracker.h"

#include <numbers>

namespace pendulum::firmware {

namespace {

// Hız süzgeci: her güncellemede yeni ölçümün ağırlığı
constexpr float kSpeedSmoothingFactor{0.2F};
constexpr float kRadiansPerRevolution{2.0F * std::numbers::pi_v<float>};

} // namespace

ShaftTracker::ShaftTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign)
    : radians_per_count_{counts_per_revolution > 0
                             ? kRadiansPerRevolution / static_cast<float>(counts_per_revolution)
                             : 0.0F},
      direction_sign_{direction_sign < 0 ? -1 : 1} {}

ShaftState ShaftTracker::update(std::int32_t raw_count, float elapsed_seconds) {
    if (!is_initialized_) {
        is_initialized_ = true;
        zero_count_ = raw_count;
        previous_count_ = raw_count;
        return ShaftState{0.0F, 0.0F};
    }

    const float signed_direction{static_cast<float>(direction_sign_)};
    const float position_radians{signed_direction * static_cast<float>(raw_count - zero_count_) * radians_per_count_};

    // Süre geçersizse hız güncellenmez, bölme hatası olmaz
    if (elapsed_seconds > 0.0F) {
        const float measured_speed{signed_direction * static_cast<float>(raw_count - previous_count_) *
                                   radians_per_count_ / elapsed_seconds};
        filtered_speed_radians_per_second_ +=
            kSpeedSmoothingFactor * (measured_speed - filtered_speed_radians_per_second_);
    }
    previous_count_ = raw_count;

    return ShaftState{position_radians, filtered_speed_radians_per_second_};
}

void ShaftTracker::rezero() {
    is_initialized_ = false;
    filtered_speed_radians_per_second_ = 0.0F;
}

float ShaftTracker::radians_per_count() const {
    return radians_per_count_;
}

} // namespace pendulum::firmware

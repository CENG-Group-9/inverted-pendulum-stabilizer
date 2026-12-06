#include "core/pendulum_angle_tracker.h"

#include <cmath>
#include <cstdlib>
#include <numbers>

namespace pendulum::firmware {

namespace {

constexpr float kPi{std::numbers::pi_v<float>};
constexpr float kTwoPi{2.0F * kPi};
// Aday Z'yi onaylamak için ikinci Z'nin tam turdan en fazla bu kadar sayım sapması kabul edilir
constexpr std::int32_t kConfirmationToleranceCounts{2};

// Açıyı [-pi, pi) aralığına sarar
[[nodiscard]] float wrap_to_pi(float angle_radians) {
    return angle_radians - kTwoPi * std::floor((angle_radians + kPi) / kTwoPi);
}

// İki Z arasındaki sayım farkının tam tur sayısından sapması
[[nodiscard]] std::int32_t remainder_to_whole_revolutions(std::int32_t count_difference,
                                                          std::int32_t counts_per_revolution) {
    std::int32_t remainder{count_difference % counts_per_revolution};
    if (remainder > counts_per_revolution / 2) {
        remainder -= counts_per_revolution;
    } else if (remainder <= -counts_per_revolution / 2) {
        remainder += counts_per_revolution;
    }
    return remainder;
}

} // namespace

PendulumAngleTracker::PendulumAngleTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign,
                                           float index_angle_radians)
    : counts_per_revolution_{counts_per_revolution > 0 ? counts_per_revolution : 1},
      direction_sign_{direction_sign < 0 ? -1 : 1},
      index_angle_radians_{index_angle_radians},
      speed_tracker_{counts_per_revolution_, direction_sign_} {}

void PendulumAngleTracker::handle_index_event(std::int32_t count_at_event) {
    if (!has_reference_) {
        reference_count_ = count_at_event;
        has_reference_ = true;
        return;
    }

    const std::int32_t count_difference{count_at_event - reference_count_};
    // Önceki Z'ye yarım turdan yakınsa gürültü ya da geri dönüş sayılır, yok sayılır
    if (std::abs(count_difference) < counts_per_revolution_ / 2) {
        return;
    }

    const std::int32_t error_counts{remainder_to_whole_revolutions(count_difference, counts_per_revolution_)};
    if (!is_angle_known_) {
        // Sapma küçükse iki Z tutarlıdır; büyükse önceki aday gürültüydü ve bu yeni aday olur
        if (std::abs(error_counts) <= kConfirmationToleranceCounts) {
            is_angle_known_ = true;
            index_error_counts_ = error_counts;
        }
    } else {
        index_error_counts_ = error_counts;
    }
    // Z her turda aynı mekanik noktadır; açı buradan yeniden hizalanır
    reference_count_ = count_at_event;
}

PendulumState PendulumAngleTracker::update(std::int32_t raw_count, const IndexReading& index,
                                           float elapsed_seconds) {
    const ShaftState shaft_state{speed_tracker_.update(raw_count, elapsed_seconds)};

    if (index.event_count != last_event_count_) {
        last_event_count_ = index.event_count;
        handle_index_event(index.count_at_event);
    }

    if (!is_angle_known_) {
        return PendulumState{false, 0.0F, shaft_state.speed_radians_per_second, 0};
    }

    const float radians_per_count{kTwoPi / static_cast<float>(counts_per_revolution_)};
    const float angle_since_index{static_cast<float>(direction_sign_) *
                                  static_cast<float>(raw_count - reference_count_) * radians_per_count};
    return PendulumState{true, wrap_to_pi(index_angle_radians_ + angle_since_index),
                         shaft_state.speed_radians_per_second, index_error_counts_};
}

} // namespace pendulum::firmware

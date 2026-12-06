#include <cmath>
#include <numbers>

#include <unity.h>

#include "core/shaft_tracker.h"

using pendulum::firmware::ShaftTracker;

namespace {

constexpr std::int32_t kCountsPerRevolution{440};
constexpr float kTolerance{1e-3F};
constexpr float kTwoPi{2.0F * std::numbers::pi_v<float>};

} // namespace

void setUp() {}
void tearDown() {}

void test_first_update_sets_zero_position() {
    ShaftTracker tracker{kCountsPerRevolution, 1};
    const auto state{tracker.update(1234, 0.01F)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, state.position_radians);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, state.speed_radians_per_second);
}

void test_full_revolution_is_two_pi() {
    ShaftTracker tracker{kCountsPerRevolution, 1};
    static_cast<void>(tracker.update(100, 0.01F));
    const auto state{tracker.update(100 + kCountsPerRevolution, 0.01F)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, kTwoPi, state.position_radians);
}

void test_negative_direction_sign_flips_position() {
    ShaftTracker tracker{kCountsPerRevolution, -1};
    static_cast<void>(tracker.update(0, 0.01F));
    const auto state{tracker.update(kCountsPerRevolution / 2, 0.01F)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -std::numbers::pi_v<float>, state.position_radians);
}

void test_constant_rate_speed_converges() {
    ShaftTracker tracker{kCountsPerRevolution, 1};
    static_cast<void>(tracker.update(0, 0.01F));
    // 44 sayım / 10 ms = 1 tur / 100 ms = 2π / 0.1 rad/s
    float speed{0.0F};
    for (int step_index{1}; step_index <= 100; ++step_index) {
        speed = tracker.update(44 * step_index, 0.01F).speed_radians_per_second;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.1F, kTwoPi / 0.1F, speed);
}

void test_zero_elapsed_time_keeps_speed_finite() {
    ShaftTracker tracker{kCountsPerRevolution, 1};
    static_cast<void>(tracker.update(0, 0.01F));
    const auto state{tracker.update(10, 0.0F)};
    TEST_ASSERT_TRUE(std::isfinite(state.speed_radians_per_second));
}

void test_invalid_counts_per_revolution_gives_zero_scale() {
    ShaftTracker tracker{0, 1};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, tracker.radians_per_count());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_first_update_sets_zero_position);
    RUN_TEST(test_full_revolution_is_two_pi);
    RUN_TEST(test_negative_direction_sign_flips_position);
    RUN_TEST(test_constant_rate_speed_converges);
    RUN_TEST(test_zero_elapsed_time_keeps_speed_finite);
    RUN_TEST(test_invalid_counts_per_revolution_gives_zero_scale);
    return UNITY_END();
}

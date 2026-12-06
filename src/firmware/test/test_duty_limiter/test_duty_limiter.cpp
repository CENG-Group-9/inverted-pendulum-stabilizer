#include <cmath>
#include <limits>

#include <unity.h>

#include "core/duty_limiter.h"

using pendulum::firmware::DutyLimiter;
using pendulum::firmware::DutyLimits;

namespace {

constexpr DutyLimits kLimits{0.30F, 0.50F};
constexpr float kTolerance{1e-5F};

} // namespace

void setUp() {}
void tearDown() {}

void test_target_is_clamped_to_max_duty() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(1.0F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.30F, limiter.target_duty_ratio());
    limiter.set_target(-1.0F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.30F, limiter.target_duty_ratio());
}

void test_nan_target_becomes_zero() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.2F);
    limiter.set_target(std::numeric_limits<float>::quiet_NaN());
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.target_duty_ratio());
}

void test_step_never_exceeds_slew_rate() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.30F);
    // 0.1 saniyede en fazla 0.05 değişebilir
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.05F, limiter.step(0.1F));
}

void test_step_reaches_target_and_stops() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.30F);
    for (int step_index{0}; step_index < 100; ++step_index) {
        static_cast<void>(limiter.step(0.1F));
    }
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.30F, limiter.current_duty_ratio());
}

void test_reversal_passes_through_zero_gradually() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.30F);
    for (int step_index{0}; step_index < 100; ++step_index) {
        static_cast<void>(limiter.step(0.1F));
    }
    limiter.set_target(-0.30F);
    const float after_one_step{limiter.step(0.1F)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.25F, after_one_step);
}

void test_invalid_elapsed_time_does_not_move() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.30F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.step(-1.0F));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.step(std::numeric_limits<float>::quiet_NaN()));
}

void test_reset_zeroes_without_ramp() {
    DutyLimiter limiter{kLimits};
    limiter.set_target(0.30F);
    static_cast<void>(limiter.step(1.0F));
    limiter.reset();
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.current_duty_ratio());
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.target_duty_ratio());
}

void test_invalid_limits_fall_back_to_no_motion() {
    DutyLimiter limiter{DutyLimits{std::numeric_limits<float>::quiet_NaN(), -3.0F}};
    limiter.set_target(1.0F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, limiter.step(10.0F));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_target_is_clamped_to_max_duty);
    RUN_TEST(test_nan_target_becomes_zero);
    RUN_TEST(test_step_never_exceeds_slew_rate);
    RUN_TEST(test_step_reaches_target_and_stops);
    RUN_TEST(test_reversal_passes_through_zero_gradually);
    RUN_TEST(test_invalid_elapsed_time_does_not_move);
    RUN_TEST(test_reset_zeroes_without_ramp);
    RUN_TEST(test_invalid_limits_fall_back_to_no_motion);
    return UNITY_END();
}

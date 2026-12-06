#include <limits>

#include <unity.h>

#include "controllers/sweep_controller.h"

using pendulum::firmware::PlantState;
using pendulum::firmware::SweepConfig;
using pendulum::firmware::SweepController;

namespace {

constexpr SweepConfig kConfig{0.40F, 3.0F};
constexpr float kTolerance{1e-5F};

PlantState at_position(float position_radians) {
    return PlantState{position_radians, 0.0F, 0.0F, 0.0F};
}

} // namespace

void setUp() {}
void tearDown() {}

void test_starts_in_positive_direction_with_configured_duty() {
    SweepController controller{kConfig};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.40F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_keeps_direction_before_turnaround() {
    SweepController controller{kConfig};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.40F, controller.compute_duty_ratio(at_position(2.9F)));
}

void test_reverses_at_positive_turnaround() {
    SweepController controller{kConfig};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.40F, controller.compute_duty_ratio(at_position(3.0F)));
}

void test_reverses_back_at_negative_turnaround() {
    SweepController controller{kConfig};
    static_cast<void>(controller.compute_duty_ratio(at_position(3.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.40F, controller.compute_duty_ratio(at_position(0.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.40F, controller.compute_duty_ratio(at_position(-3.0F)));
}

void test_does_not_flip_repeatedly_while_beyond_turnaround() {
    SweepController controller{kConfig};
    static_cast<void>(controller.compute_duty_ratio(at_position(3.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.40F, controller.compute_duty_ratio(at_position(3.5F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.40F, controller.compute_duty_ratio(at_position(3.2F)));
}

void test_reset_returns_to_positive_direction() {
    SweepController controller{kConfig};
    static_cast<void>(controller.compute_duty_ratio(at_position(3.0F)));
    controller.reset();
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.40F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_non_finite_position_stops_motor() {
    SweepController controller{kConfig};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F,
                             controller.compute_duty_ratio(at_position(std::numeric_limits<float>::quiet_NaN())));
}

void test_invalid_config_means_no_motion() {
    SweepController no_turnaround{SweepConfig{0.40F, 0.0F}};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, no_turnaround.compute_duty_ratio(at_position(0.0F)));
    SweepController bad_duty{SweepConfig{std::numeric_limits<float>::quiet_NaN(), 3.0F}};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, bad_duty.compute_duty_ratio(at_position(0.0F)));
}

void test_duty_is_clamped_to_one() {
    SweepController controller{SweepConfig{5.0F, 3.0F}};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 1.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_starts_in_positive_direction_with_configured_duty);
    RUN_TEST(test_keeps_direction_before_turnaround);
    RUN_TEST(test_reverses_at_positive_turnaround);
    RUN_TEST(test_reverses_back_at_negative_turnaround);
    RUN_TEST(test_does_not_flip_repeatedly_while_beyond_turnaround);
    RUN_TEST(test_reset_returns_to_positive_direction);
    RUN_TEST(test_non_finite_position_stops_motor);
    RUN_TEST(test_invalid_config_means_no_motion);
    RUN_TEST(test_duty_is_clamped_to_one);
    return UNITY_END();
}

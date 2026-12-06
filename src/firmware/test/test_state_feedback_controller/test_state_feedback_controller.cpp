#include <limits>

#include <unity.h>

#include "controllers/state_feedback_controller.h"

using pendulum::firmware::PlantState;
using pendulum::firmware::StateFeedbackController;

namespace {
constexpr float kTolerance{1e-5F};
} // namespace

void setUp() {}
void tearDown() {}

void test_output_is_negative_gain_times_state() {
    StateFeedbackController controller{StateFeedbackController::Gains{1.0F, 2.0F, 3.0F, 4.0F}};
    const float duty{controller.compute_duty_ratio(PlantState{1.0F, 1.0F, 1.0F, 1.0F})};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -10.0F, duty);
}

void test_zero_gains_give_zero_output() {
    StateFeedbackController controller{StateFeedbackController::Gains{0.0F, 0.0F, 0.0F, 0.0F}};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(PlantState{5.0F, 5.0F, 5.0F, 5.0F}));
}

void test_non_finite_state_gives_zero_output() {
    StateFeedbackController controller{StateFeedbackController::Gains{1.0F, 1.0F, 1.0F, 1.0F}};
    const float not_a_number{std::numeric_limits<float>::quiet_NaN()};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(PlantState{not_a_number, 0.0F, 0.0F, 0.0F}));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_output_is_negative_gain_times_state);
    RUN_TEST(test_zero_gains_give_zero_output);
    RUN_TEST(test_non_finite_state_gives_zero_output);
    return UNITY_END();
}

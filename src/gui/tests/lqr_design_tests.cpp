#include <cmath>

#include "core/lqr_design.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
void test_lqr_gains_are_finite_and_real_feedback() {
    const std::optional<LqrGains> gains = solve_lqr_gains();
    PENDULUM_CHECK(gains.has_value());
    if (!gains) {
        return;
    }
    for (const double gain : *gains) {
        PENDULUM_CHECK(std::isfinite(gain));
    }
    PENDULUM_CHECK(std::abs((*gains)[0]) > 1e-3); // the position gain is not numerically zero
}

void test_lqr_solution_is_deterministic() {
    PENDULUM_CHECK(solve_lqr_gains() == solve_lqr_gains());
}

void test_observer_gains_are_finite() {
    const std::optional<ObserverGains> gains = solve_observer_gains();
    PENDULUM_CHECK(gains.has_value());
    if (!gains) {
        return;
    }
    for (const auto& row : *gains) {
        for (const double value : row) {
            PENDULUM_CHECK(std::isfinite(value));
        }
    }
}

void test_cached_design_matches_the_solvers() {
    const ControllerDesign& design = controller_design();
    PENDULUM_CHECK(design.is_valid);
    PENDULUM_CHECK(design.lqr_gains == *solve_lqr_gains());
    PENDULUM_CHECK(&design == &controller_design());
}

void test_discrete_model_is_close_to_identity_for_a_tiny_step() {
    const DiscreteLinearModel model = discrete_linear_model();
    for (std::size_t row = 0; row < 4; ++row) {
        PENDULUM_CHECK_NEAR(model.state_transition[row][row], 1.0, 0.05); // back-EMF damping bends row 1
    }
    PENDULUM_CHECK_NEAR(model.state_transition[0][1], 0.001, 5e-5); // position integrates velocity
    PENDULUM_CHECK(model.input_transition[1][0] > 0.0); // positive volts accelerate the cart right
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("lqr gains", test_lqr_gains_are_finite_and_real_feedback);
    run_test("lqr deterministic", test_lqr_solution_is_deterministic);
    run_test("observer gains", test_observer_gains_are_finite);
    run_test("cached design", test_cached_design_matches_the_solvers);
    run_test("discrete model", test_discrete_model_is_close_to_identity_for_a_tiny_step);
    return pendulum::gui::testing::finish_tests();
}

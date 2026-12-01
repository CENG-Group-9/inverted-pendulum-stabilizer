#pragma once
#include <array>
#include <cstddef>
#include <optional>

namespace pendulum::gui {
template <std::size_t Rows, std::size_t Columns>
using Matrix = std::array<std::array<double, Columns>, Rows>;

// Linearised cart-pole about upright, driven by the DC motor (input is volts), at the 1 ms step.
struct DiscreteLinearModel {
    Matrix<4, 4> state_transition{};
    Matrix<4, 1> input_transition{};
};

// Steady-state Kalman gains: rows are position, velocity, angle, angular velocity, voltage
// disturbance; columns are the position and angle measurement.
using ObserverGains = Matrix<5, 2>;

// Gains for volts = -gains . error with the state [position, velocity, angle, angular velocity].
using LqrGains = std::array<double, 4>;

struct ControllerDesign {
    bool is_valid{false}; // false when a Riccati iteration failed
    DiscreteLinearModel model;
    LqrGains lqr_gains{};
    ObserverGains observer_gains{};
};

[[nodiscard]] DiscreteLinearModel discrete_linear_model();
// nullopt when the iteration does not converge or the closed loop is not stable.
[[nodiscard]] std::optional<LqrGains> solve_lqr_gains();
[[nodiscard]] std::optional<ObserverGains> solve_observer_gains();
// Solved once on first use.
[[nodiscard]] const ControllerDesign& controller_design();
} // namespace pendulum::gui

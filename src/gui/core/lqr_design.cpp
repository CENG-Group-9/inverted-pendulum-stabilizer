#include "core/lqr_design.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "core/simulation_constants.h"

namespace pendulum::gui {
namespace {
constexpr std::size_t kStateCount = 4;
constexpr std::size_t kObserverStateCount = 5;
constexpr std::size_t kMeasurementCount = 2;
constexpr std::size_t kPositionIndex = 0;
constexpr std::size_t kAngleIndex = 2;
constexpr std::size_t kDisturbanceIndex = 4;
constexpr int kTaylorOrderCount = 6;
constexpr int kLqrMaximumIterations = 20000;
constexpr int kObserverMaximumIterations = 400000;
constexpr double kLqrConvergenceFactor = 1e-7;
constexpr double kObserverConvergence = 1e-9;
constexpr double kTinyValue = 1e-18;
constexpr int kSquaringCount = 30;

template <std::size_t Rows, std::size_t Columns>
Matrix<Rows, Columns> zeros() {
    return Matrix<Rows, Columns>{};
}

template <std::size_t Size>
Matrix<Size, Size> identity() {
    Matrix<Size, Size> result{};
    for (std::size_t index = 0; index < Size; ++index) {
        result[index][index] = 1.0;
    }
    return result;
}

template <std::size_t Rows, std::size_t Inner, std::size_t Columns>
Matrix<Rows, Columns> multiply(const Matrix<Rows, Inner>& left, const Matrix<Inner, Columns>& right) {
    Matrix<Rows, Columns> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t inner = 0; inner < Inner; ++inner) {
            const double value = left[row][inner];
            if (value == 0.0) {
                continue;
            }
            for (std::size_t column = 0; column < Columns; ++column) {
                result[row][column] += value * right[inner][column];
            }
        }
    }
    return result;
}

template <std::size_t Rows, std::size_t Columns>
Matrix<Columns, Rows> transpose(const Matrix<Rows, Columns>& matrix) {
    Matrix<Columns, Rows> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            result[column][row] = matrix[row][column];
        }
    }
    return result;
}

template <std::size_t Rows, std::size_t Columns>
Matrix<Rows, Columns> add(const Matrix<Rows, Columns>& left, const Matrix<Rows, Columns>& right) {
    Matrix<Rows, Columns> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            result[row][column] = left[row][column] + right[row][column];
        }
    }
    return result;
}

template <std::size_t Rows, std::size_t Columns>
Matrix<Rows, Columns> scale(const Matrix<Rows, Columns>& matrix, double factor) {
    Matrix<Rows, Columns> result{};
    for (std::size_t row = 0; row < Rows; ++row) {
        for (std::size_t column = 0; column < Columns; ++column) {
            result[row][column] = matrix[row][column] * factor;
        }
    }
    return result;
}

template <std::size_t Size>
Matrix<Size, Size> symmetrize(const Matrix<Size, Size>& matrix) {
    Matrix<Size, Size> result{};
    for (std::size_t row = 0; row < Size; ++row) {
        for (std::size_t column = 0; column < Size; ++column) {
            result[row][column] = (matrix[row][column] + matrix[column][row]) / 2.0;
        }
    }
    return result;
}

template <std::size_t Size>
double frobenius_norm(const Matrix<Size, Size>& matrix) {
    double sum_of_squares{0.0};
    for (const auto& row : matrix) {
        for (const double value : row) {
            sum_of_squares += value * value;
        }
    }
    return std::sqrt(sum_of_squares);
}

// Repeated squaring with renormalisation: rho = ||M^(2^k)||^(1 / 2^k).
template <std::size_t Size>
double spectral_radius(const Matrix<Size, Size>& matrix) {
    Matrix<Size, Size> power = matrix;
    double log_scale{0.0};
    for (int squaring = 0; squaring < kSquaringCount; ++squaring) {
        const double norm = frobenius_norm(power);
        if (!std::isfinite(norm)) {
            return std::numeric_limits<double>::infinity();
        }
        if (norm == 0.0) {
            return 0.0;
        }
        const Matrix<Size, Size> normalised = scale(power, 1.0 / norm);
        power = multiply(normalised, normalised);
        log_scale = 2.0 * (log_scale + std::log(norm));
    }
    const double norm = frobenius_norm(power);
    if (norm == 0.0) {
        return 0.0;
    }
    return std::exp((log_scale + std::log(norm)) / std::pow(2.0, kSquaringCount));
}
} // namespace

DiscreteLinearModel discrete_linear_model() {
    constexpr double kTotalMassKilograms =
        kCartMassKilograms + kMotorReflectedMassKilograms + kPendulumMassKilograms;
    constexpr double kCouplingMass = kPendulumMassKilograms * kPendulumCentreOfMassMeters;
    constexpr double kDeterminant =
        kTotalMassKilograms * kPendulumInertiaKilogramMetersSquared - kCouplingMass * kCouplingMass;
    constexpr double kGravityTorqueGain = kCouplingMass * kGravityMetersPerSecondSquared;
    constexpr double kCartForceAcceleration = kPendulumInertiaKilogramMetersSquared / kDeterminant;
    constexpr double kRodForceAcceleration = -kCouplingMass / kDeterminant;
    constexpr double kDamping = kMotorBackEmfDampingNewtonSecondsPerMeter;

    // State derivative = state matrix * state + input matrix * volts.
    Matrix<4, 4> state_matrix{};
    state_matrix[0][1] = 1.0;
    state_matrix[1][1] = -kDamping * kCartForceAcceleration;
    state_matrix[1][2] = -kCouplingMass * kGravityTorqueGain / kDeterminant;
    state_matrix[2][3] = 1.0;
    state_matrix[3][1] = -kDamping * kRodForceAcceleration;
    state_matrix[3][2] = kTotalMassKilograms * kGravityTorqueGain / kDeterminant;
    Matrix<4, 1> input_matrix{};
    input_matrix[1][0] = kForcePerVoltNewtons * kCartForceAcceleration;
    input_matrix[3][0] = kForcePerVoltNewtons * kRodForceAcceleration;

    // exp(A dt) and the integral of exp(A s) B ds as Taylor series (dt is tiny).
    Matrix<4, 4> state_transition = identity<4>();
    Matrix<4, 1> input_transition = zeros<4, 1>();
    Matrix<4, 4> power_term = identity<4>();
    double factorial{1.0};
    for (int order = 0; order < kTaylorOrderCount; ++order) {
        if (order > 0) {
            power_term = multiply(power_term, state_matrix);
            factorial *= order;
            state_transition =
                add(state_transition,
                    scale(power_term, std::pow(kIntegrationStepSeconds, order) / factorial));
        }
        input_transition = add(
            input_transition,
            scale(multiply(power_term, input_matrix),
                  std::pow(kIntegrationStepSeconds, order + 1) / (factorial * (order + 1))));
    }
    return DiscreteLinearModel{state_transition, input_transition};
}

std::optional<LqrGains> solve_lqr_gains() {
    const DiscreteLinearModel model = discrete_linear_model();
    const std::array<double, kStateCount> state_weights{kLqrPositionWeight, kLqrVelocityWeight,
                                                        kLqrAngleWeight,
                                                        kLqrAngularVelocityWeight};
    const Matrix<4, 4> transition_transposed = transpose(model.state_transition);
    const Matrix<1, 4> input_transposed = transpose(model.input_transition);
    Matrix<4, 4> riccati = zeros<4, 4>();
    for (std::size_t index = 0; index < kStateCount; ++index) {
        riccati[index][index] = state_weights[index];
    }
    Matrix<1, 4> gain_row{};
    bool is_converged{false};
    for (int iteration = 0; iteration < kLqrMaximumIterations; ++iteration) {
        const Matrix<1, 4> input_projection = multiply(input_transposed, riccati);
        const double denominator =
            kLqrVoltageWeight + multiply(input_projection, model.input_transition)[0][0];
        gain_row = scale(multiply(input_projection, model.state_transition), 1.0 / denominator);
        const Matrix<4, 4> correction =
            multiply(multiply(transition_transposed, transpose(input_projection)), gain_row);
        Matrix<4, 4> next = symmetrize(add(
            multiply(multiply(transition_transposed, riccati), model.state_transition),
            scale(correction, -1.0)));
        double largest_change{0.0};
        for (std::size_t row = 0; row < kStateCount; ++row) {
            for (std::size_t column = 0; column < kStateCount; ++column) {
                const double value = next[row][column] + (row == column ? state_weights[row] : 0.0);
                largest_change = std::max(largest_change, std::abs(value - riccati[row][column]));
                next[row][column] = value;
            }
        }
        riccati = next;
        const bool is_finite = std::isfinite(largest_change) &&
                               std::ranges::all_of(gain_row[0], [](double value) {
                                   return std::isfinite(value);
                               });
        if (!is_finite) {
            return std::nullopt;
        }
        if (largest_change < kLqrConvergenceFactor * (1.0 + riccati[kAngleIndex][kAngleIndex])) {
            is_converged = true;
            break;
        }
    }
    if (!is_converged) {
        return std::nullopt;
    }
    const Matrix<4, 4> closed_loop =
        add(model.state_transition, scale(multiply(model.input_transition, gain_row), -1.0));
    if (!(spectral_radius(closed_loop) < 1.0)) {
        return std::nullopt;
    }
    return gain_row[0];
}

std::optional<ObserverGains> solve_observer_gains() {
    const DiscreteLinearModel model = discrete_linear_model();
    Matrix<5, 5> state_transition{};
    Matrix<5, 5> process_noise{};
    for (std::size_t row = 0; row < kObserverStateCount; ++row) {
        for (std::size_t column = 0; column < kObserverStateCount; ++column) {
            if (row < kStateCount && column < kStateCount) {
                state_transition[row][column] = model.state_transition[row][column];
            } else if (row < kStateCount) {
                state_transition[row][column] = model.input_transition[row][0];
            } else {
                state_transition[row][column] = column == kDisturbanceIndex ? 1.0 : 0.0;
            }
        }
        process_noise[row][row] = kObserverProcessNoise[row];
    }
    constexpr double kPositionVariance = kObserverPositionNoiseMeters * kObserverPositionNoiseMeters;
    constexpr double kAngleVariance = kObserverAngleNoiseRadians * kObserverAngleNoiseRadians;
    const Matrix<5, 5> transition_transposed = transpose(state_transition);
    Matrix<5, 5> covariance = identity<5>();
    ObserverGains gains{};
    bool is_converged{false};
    for (int iteration = 0; iteration < kObserverMaximumIterations; ++iteration) {
        const Matrix<5, 5> predicted = symmetrize(
            add(multiply(multiply(state_transition, covariance), transition_transposed),
                process_noise));
        // Innovation covariance: rows and columns of the two measured states plus the noise.
        const double position_innovation = predicted[kPositionIndex][kPositionIndex] + kPositionVariance;
        const double cross_innovation = predicted[kPositionIndex][kAngleIndex];
        const double angle_innovation = predicted[kAngleIndex][kAngleIndex] + kAngleVariance;
        const double determinant =
            position_innovation * angle_innovation - cross_innovation * cross_innovation;
        Matrix<2, 2> inverse{};
        inverse[0][0] = angle_innovation / determinant;
        inverse[0][1] = -cross_innovation / determinant;
        inverse[1][0] = -cross_innovation / determinant;
        inverse[1][1] = position_innovation / determinant;
        Matrix<5, 2> cross{};
        for (std::size_t row = 0; row < kObserverStateCount; ++row) {
            cross[row][0] = predicted[row][kPositionIndex];
            cross[row][1] = predicted[row][kAngleIndex];
        }
        gains = multiply(cross, inverse);
        Matrix<5, 5> next{};
        double largest_change{0.0};
        for (std::size_t row = 0; row < kObserverStateCount; ++row) {
            for (std::size_t column = 0; column < kObserverStateCount; ++column) {
                const double value = predicted[row][column] -
                                     gains[row][0] * predicted[kPositionIndex][column] -
                                     gains[row][1] * predicted[kAngleIndex][column];
                next[row][column] = value;
                largest_change = std::max(largest_change,
                                          std::abs(value - covariance[row][column]) /
                                              (kTinyValue + std::abs(value)));
            }
        }
        covariance = symmetrize(next);
        if (!std::isfinite(largest_change)) {
            return std::nullopt;
        }
        if (largest_change < kObserverConvergence) {
            is_converged = true;
            break;
        }
    }
    if (!is_converged) {
        return std::nullopt;
    }
    for (const auto& row : gains) {
        for (const double value : row) {
            if (!std::isfinite(value)) {
                return std::nullopt;
            }
        }
    }
    // Error dynamics of the corrected estimate: (I - K C) F.
    Matrix<5, 5> correction = identity<5>();
    for (std::size_t row = 0; row < kObserverStateCount; ++row) {
        correction[row][kPositionIndex] -= gains[row][0];
        correction[row][kAngleIndex] -= gains[row][1];
    }
    if (!(spectral_radius(multiply(correction, state_transition)) < 1.0)) {
        return std::nullopt;
    }
    return gains;
}

const ControllerDesign& controller_design() {
    static const ControllerDesign design = [] {
        ControllerDesign result{};
        const std::optional<LqrGains> lqr_gains = solve_lqr_gains();
        const std::optional<ObserverGains> observer_gains = solve_observer_gains();
        result.model = discrete_linear_model();
        if (lqr_gains && observer_gains) {
            result.is_valid = true;
            result.lqr_gains = *lqr_gains;
            result.observer_gains = *observer_gains;
        }
        return result;
    }();
    return design;
}
} // namespace pendulum::gui

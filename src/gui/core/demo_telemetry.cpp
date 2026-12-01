#include "core/demo_telemetry.h"

#include <cmath>
#include <numbers>

namespace pendulum::gui {
namespace {
// The cart slides back and forth along the rail.
constexpr double kCartMaximumOffsetMeters = 0.35;
constexpr double kCartMotionPeriodSeconds = 5.2;

// The rod sways around upright.
constexpr double kRodMaximumTiltRadians = 1.0;
constexpr double kRodMotionPeriodSeconds = 3.0;
constexpr double kRodMotionPhaseOffsetRadians = 2.0;

constexpr double kTwoPiRadians = 2.0 * std::numbers::pi;
constexpr double kCartPhaseRateRadiansPerSecond = kTwoPiRadians / kCartMotionPeriodSeconds;
constexpr double kRodPhaseRateRadiansPerSecond = kTwoPiRadians / kRodMotionPeriodSeconds;

double cart_phase_radians(double elapsed_seconds) {
    return kCartPhaseRateRadiansPerSecond * elapsed_seconds;
}
} // namespace

Telemetry demo_telemetry(double elapsed_seconds) {
    const double rod_phase_radians =
        kRodPhaseRateRadiansPerSecond * elapsed_seconds + kRodMotionPhaseOffsetRadians;

    Telemetry telemetry{};
    telemetry.time_seconds = elapsed_seconds;
    telemetry.cart_position_meters =
        kCartMaximumOffsetMeters * std::sin(cart_phase_radians(elapsed_seconds));
    telemetry.cart_velocity_meters_per_second = kCartMaximumOffsetMeters *
                                                kCartPhaseRateRadiansPerSecond *
                                                std::cos(cart_phase_radians(elapsed_seconds));
    telemetry.rod_angle_radians = kRodMaximumTiltRadians * std::sin(rod_phase_radians);
    telemetry.rod_angular_velocity_radians_per_second =
        kRodMaximumTiltRadians * kRodPhaseRateRadiansPerSecond * std::cos(rod_phase_radians);
    return telemetry;
}

double demo_cart_acceleration_meters_per_second_squared(double elapsed_seconds) {
    return -kCartMaximumOffsetMeters * kCartPhaseRateRadiansPerSecond *
           kCartPhaseRateRadiansPerSecond * std::sin(cart_phase_radians(elapsed_seconds));
}
} // namespace pendulum::gui

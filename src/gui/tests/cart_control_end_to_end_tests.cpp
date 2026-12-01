#include <algorithm>
#include <cmath>
#include <memory>

#include "core/cart_control.h"
#include "core/pendulum_link.h"
#include "core/simulated_serial_port.h"
#include "core/simulation_constants.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kFrameSeconds = 0.01;
constexpr double kStartClockSeconds = 100.0;

// The real link and cart controller over the built-in simulator, on a hand-driven clock.
class Rig {
  public:
    Rig()
        : link_{std::make_unique<SimulatedSerialPort>([this] { return now_seconds_; })} {
        PENDULUM_CHECK(link_.connect(kSimulationPortName));
        // Let telemetry arrive so the link is Receiving and the mode is known.
        run_for(0.2);
        PENDULUM_CHECK(link_.state() == LinkState::Receiving);
        PENDULUM_CHECK(link_.mode() == PendulumMode::Idle);
    }

    // One GUI frame: the clock moves, the link is polled, the controller runs.
    void frame(bool is_controller_running = true) {
        now_seconds_ += kFrameSeconds;
        link_.poll(now_seconds_);
        if (is_controller_running) {
            controller_.update(link_, now_seconds_);
        }
        const double position_meters =
            link_.latest_telemetry() ? link_.latest_telemetry()->cart_position_meters : 0.0;
        maximum_position_meters_ = std::max(maximum_position_meters_, position_meters);
        minimum_position_meters_ = std::min(minimum_position_meters_, position_meters);
    }

    void run_for(double duration_seconds, bool is_controller_running = true) {
        const double end_seconds = now_seconds_ + duration_seconds;
        while (now_seconds_ < end_seconds - 1e-9) {
            frame(is_controller_running);
        }
    }

    [[nodiscard]] double position_meters() const {
        return link_.latest_telemetry()->cart_position_meters;
    }
    [[nodiscard]] double velocity_meters_per_second() const {
        return link_.latest_telemetry()->cart_velocity_meters_per_second;
    }

    PendulumLink& link() { return link_; }
    CartController& controller() { return controller_; }
    [[nodiscard]] double maximum_position_meters() const { return maximum_position_meters_; }
    [[nodiscard]] double minimum_position_meters() const { return minimum_position_meters_; }

  private:
    double now_seconds_{kStartClockSeconds};
    PendulumLink link_;
    CartController controller_;
    double maximum_position_meters_{0.0};
    double minimum_position_meters_{0.0};
};

void test_target_from_idle_settles_near_the_target() {
    Rig rig;
    rig.controller().request_target(0.2);
    rig.run_for(8.0);
    PENDULUM_CHECK_NEAR(rig.position_meters(), 0.2, 0.02);
    PENDULUM_CHECK_NEAR(rig.velocity_meters_per_second(), 0.0, 0.02);
    PENDULUM_CHECK(rig.link().mode() == PendulumMode::Idle);

    // And back to the other side.
    rig.controller().request_target(-0.3);
    rig.run_for(8.0);
    PENDULUM_CHECK_NEAR(rig.position_meters(), -0.3, 0.02);
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters);
    PENDULUM_CHECK(rig.minimum_position_meters() > -kTargetLimitMeters);
}

void test_drive_right_for_one_second_then_release_stops_the_cart() {
    Rig rig;
    const double start_position_meters = rig.position_meters();
    rig.controller().set_hold_direction(HoldDirection::Right);
    rig.run_for(1.0);
    PENDULUM_CHECK(rig.controller().is_driving());
    PENDULUM_CHECK(rig.position_meters() > start_position_meters + 0.02); // it moved
    PENDULUM_CHECK(rig.velocity_meters_per_second() > 0.05);

    rig.controller().set_hold_direction(HoldDirection::None);
    rig.run_for(2.0);
    PENDULUM_CHECK(!rig.controller().is_driving());
    PENDULUM_CHECK_NEAR(rig.velocity_meters_per_second(), 0.0, 0.02);
    const double stopped_position_meters = rig.position_meters();
    rig.run_for(1.0);
    PENDULUM_CHECK_NEAR(rig.position_meters(), stopped_position_meters, 0.01); // it stays put
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters);
}

void test_gui_freeze_stops_the_cart_through_the_dead_man() {
    Rig rig;
    rig.controller().set_hold_direction(HoldDirection::Right);
    rig.run_for(1.0);
    PENDULUM_CHECK(rig.velocity_meters_per_second() > 0.05);

    // The controller stops being called (frozen GUI) but the link keeps its heartbeat going:
    // no drive line arrives, so the device stops the cart on its own.
    rig.run_for(3.0, false);
    PENDULUM_CHECK_NEAR(rig.velocity_meters_per_second(), 0.0, 0.02);
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters);
}

void test_a_long_drive_never_passes_the_soft_limit() {
    Rig rig;
    rig.controller().set_drive_speed(kDriveMaximumSpeedMetersPerSecond);
    rig.controller().set_hold_direction(HoldDirection::Right);
    rig.run_for(6.0);
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters);
    PENDULUM_CHECK(rig.position_meters() > kTargetLimitMeters - 0.1); // it did get near the end

    rig.controller().set_hold_direction(HoldDirection::Left);
    rig.run_for(10.0);
    PENDULUM_CHECK(rig.minimum_position_meters() > -kTargetLimitMeters);
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters);
}

void test_target_at_the_slider_limit_stays_inside_the_soft_limit() {
    Rig rig;
    rig.controller().request_target(10.0); // clamped to the slider limit
    rig.run_for(8.0);
    PENDULUM_CHECK(rig.maximum_position_meters() < kTargetLimitMeters + 0.01);
    PENDULUM_CHECK(rig.maximum_position_meters() < kRailHalfTravelMeters);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("target_settles", test_target_from_idle_settles_near_the_target);
    run_test("drive_release_stops", test_drive_right_for_one_second_then_release_stops_the_cart);
    run_test("dead_man", test_gui_freeze_stops_the_cart_through_the_dead_man);
    run_test("soft_limit_never_passed", test_a_long_drive_never_passes_the_soft_limit);
    run_test("target_at_limit", test_target_at_the_slider_limit_stays_inside_the_soft_limit);
    return pendulum::gui::testing::finish_tests();
}

#include <cmath>
#include <memory>
#include <string>

#include "core/cart_control.h"
#include "core/pendulum_link.h"
#include "core/simulation_constants.h"
#include "fake_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;
using pendulum::gui::testing::FakeSerialPort;

namespace {
constexpr double kTolerance = 1e-9;
constexpr const char* kPortPath = "COM_TEST";
constexpr double kFrameSeconds = 0.01;

// Owns a link whose fake port stays observable from the test.
struct Fixture {
    Fixture() {
        auto fake_port = std::make_unique<FakeSerialPort>();
        port = fake_port.get();
        link = std::make_unique<PendulumLink>(std::move(fake_port));
        PENDULUM_CHECK(link->connect(kPortPath));
    }

    // One telemetry sample (and optionally a mode line) arrives, then the link is polled.
    void receive(double now_seconds, const std::string& mode_name, double cart_position_meters) {
        std::string text;
        if (!mode_name.empty()) {
            text += "mode," + mode_name + "\n";
        }
        text += std::to_string(cart_position_meters) + ",0.0,3.1,0.0\n";
        port->queue_incoming(text);
        link->poll(now_seconds);
    }

    [[nodiscard]] std::size_t count_lines_starting_with(const std::string& prefix) const {
        std::size_t count{0};
        for (const std::string& line : port->written_lines) {
            if (line.starts_with(prefix)) {
                ++count;
            }
        }
        return count;
    }

    FakeSerialPort* port{nullptr};
    std::unique_ptr<PendulumLink> link;
};

// Runs frames of 10 ms from start to end, with a fresh sample every frame.
void run_frames(Fixture& fixture, CartController& controller, const std::string& mode_name,
                double start_seconds, double end_seconds, double cart_position_meters = 0.0) {
    for (double now = start_seconds; now < end_seconds - 1e-9; now += kFrameSeconds) {
        fixture.receive(now, now == start_seconds ? mode_name : std::string{}, cart_position_meters);
        controller.update(*fixture.link, now);
    }
}

void test_end_fade_function() {
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(0.2, 0.0), 0.2, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(-0.2, 0.0), -0.2, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(0.0, 0.1), 0.0, kTolerance);
    // Clamped to the drive range.
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(5.0, 0.0), kDriveMaximumSpeedMetersPerSecond,
                        kTolerance);
    // Half way through the fade distance the speed is halved.
    const double fade_distance = drive_end_fade_distance_meters(0.2);
    PENDULUM_CHECK_NEAR(fade_distance, 0.2 * 0.2 / (2.0 * 0.6) + 0.01, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(0.2, kTargetLimitMeters - fade_distance * 0.5),
                        0.1, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(-0.2, -kTargetLimitMeters + fade_distance * 0.5),
                        -0.1, kTolerance);
    // At and beyond the soft limit the drive toward it is 0; away from it is not faded.
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(0.2, kTargetLimitMeters), 0.0, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(0.2, kRailHalfTravelMeters), 0.0, kTolerance);
    PENDULUM_CHECK_NEAR(drive_velocity_with_end_fade(-0.2, kTargetLimitMeters), -0.2, kTolerance);
}

void test_target_shaping() {
    PENDULUM_CHECK_NEAR(clamp_target_meters(1.0), kTargetLimitMeters, kTolerance);
    PENDULUM_CHECK_NEAR(clamp_target_meters(-1.0), -kTargetLimitMeters, kTolerance);
    PENDULUM_CHECK_NEAR(clamp_target_meters(0.1), 0.1, kTolerance);
    PENDULUM_CHECK_NEAR(kTargetLimitMeters, 0.378, kTolerance);

    PENDULUM_CHECK_NEAR(advance_hold_target_meters(0.0, HoldDirection::Right, 0.5),
                        0.5 * kHoldTargetSpeedMetersPerSecond, kTolerance);
    PENDULUM_CHECK_NEAR(advance_hold_target_meters(0.0, HoldDirection::Left, 0.5),
                        -0.5 * kHoldTargetSpeedMetersPerSecond, kTolerance);
    PENDULUM_CHECK_NEAR(advance_hold_target_meters(0.1, HoldDirection::None, 0.5), 0.1, kTolerance);
    PENDULUM_CHECK_NEAR(advance_hold_target_meters(0.37, HoldDirection::Right, 10.0),
                        kTargetLimitMeters, kTolerance);
    PENDULUM_CHECK_NEAR(kHoldTargetSpeedMetersPerSecond, 0.168, kTolerance);
}

void test_soft_limit_warning() {
    PENDULUM_CHECK(!is_near_soft_limit(0.0));
    PENDULUM_CHECK(!is_near_soft_limit(kTargetLimitMeters - kSoftLimitWarningMarginMeters - 0.001));
    PENDULUM_CHECK(is_near_soft_limit(kTargetLimitMeters - kSoftLimitWarningMarginMeters));
    PENDULUM_CHECK(is_near_soft_limit(-kTargetLimitMeters));
    PENDULUM_CHECK(is_near_soft_limit(kRailHalfTravelMeters));
}

void test_availability_follows_mode() {
    Fixture fixture;
    CartControlAvailability availability = cart_control_availability(*fixture.link);
    PENDULUM_CHECK(availability.mode == CartControlMode::Blocked); // no telemetry yet
    PENDULUM_CHECK(!availability.block_reason.empty());

    fixture.receive(0.0, "idle", 0.0);
    PENDULUM_CHECK(cart_control_availability(*fixture.link).mode == CartControlMode::Drive);
    fixture.receive(0.1, "stabilize", 0.0);
    PENDULUM_CHECK(cart_control_availability(*fixture.link).mode == CartControlMode::Target);
    fixture.receive(0.2, "swing_up", 0.0);
    availability = cart_control_availability(*fixture.link);
    PENDULUM_CHECK(availability.mode == CartControlMode::Blocked);
    PENDULUM_CHECK(availability.block_reason == "Swing-up in progress");
    fixture.receive(0.3, "fault", 0.0);
    PENDULUM_CHECK(cart_control_availability(*fixture.link).mode == CartControlMode::Blocked);

    fixture.link->poll(5.0); // telemetry goes stale
    availability = cart_control_availability(*fixture.link);
    PENDULUM_CHECK(availability.mode == CartControlMode::Blocked);
    fixture.link->disconnect();
    PENDULUM_CHECK(cart_control_availability(*fixture.link).block_reason == "Not connected");
}

void test_unknown_mode_blocks_cart_control() {
    Fixture fixture;
    CartController controller;
    fixture.receive(0.0, "", 0.0); // fresh telemetry, the device never reported a mode
    const CartControlAvailability availability = cart_control_availability(*fixture.link);
    PENDULUM_CHECK(availability.mode == CartControlMode::Blocked);
    PENDULUM_CHECK(availability.block_reason == "Device mode unknown");
    controller.set_hold_direction(HoldDirection::Right);
    controller.request_target(0.1);
    run_frames(fixture, controller, "", 0.1, 0.5);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);
}

void test_mode_command_resets_the_target_to_zero() {
    Fixture fixture;
    CartController controller;
    controller.request_target(0.2);
    PENDULUM_CHECK_NEAR(controller.target_meters(), 0.2, kTolerance);
    controller.on_mode_command_sent(*fixture.link, 1.0);
    PENDULUM_CHECK_NEAR(controller.target_meters(), 0.0, kTolerance);
}

void test_held_key_drives_at_the_mobile_cadence_and_stops_once() {
    Fixture fixture;
    CartController controller;
    run_frames(fixture, controller, "idle", 0.0, 0.1);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);

    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "", 0.1, 0.6);
    // 0.5 s at one command per 50 ms.
    const std::size_t drive_count = fixture.count_lines_starting_with("drive,");
    PENDULUM_CHECK(drive_count >= 9 && drive_count <= 11);
    PENDULUM_CHECK(controller.is_driving());
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);
    PENDULUM_CHECK(fixture.port->count_written("drive,1,0.2000\n") == 1);

    controller.set_hold_direction(HoldDirection::None);
    run_frames(fixture, controller, "", 0.6, 1.5);
    // Exactly one drive 0 after the last nonzero drive, then silence.
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == drive_count + 1);
    std::string last_drive_line;
    for (const std::string& line : fixture.port->written_lines) {
        if (line.starts_with("drive,")) {
            last_drive_line = line;
        }
    }
    PENDULUM_CHECK(last_drive_line.ends_with(",0.0000\n"));
    PENDULUM_CHECK(!controller.is_driving());
}

void test_drive_fades_to_zero_at_the_soft_limit() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "idle", 0.0, 0.3, kTargetLimitMeters);
    // At the soft limit a drive toward it is never sent.
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);
    // Away from it the drive goes out.
    controller.set_hold_direction(HoldDirection::Left);
    run_frames(fixture, controller, "", 0.3, 0.6, kTargetLimitMeters);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") > 0);
}

void test_slider_target_is_rate_limited_and_last_value_goes_out() {
    Fixture fixture;
    CartController controller;
    run_frames(fixture, controller, "stabilize", 0.0, 0.1);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);

    // The slider moves every frame for 0.5 s.
    double now = 0.1;
    for (int frame = 0; frame < 50; ++frame, now += kFrameSeconds) {
        controller.request_target(0.001 * (frame + 1));
        fixture.receive(now, "", 0.0);
        controller.update(*fixture.link, now);
    }
    const std::size_t sent_while_moving = fixture.count_lines_starting_with("set_target,");
    PENDULUM_CHECK(sent_while_moving >= 9 && sent_while_moving <= 11);

    // Standing still: the final value goes out once, then nothing more.
    run_frames(fixture, controller, "", now, now + 0.5);
    const std::size_t sent_after = fixture.count_lines_starting_with("set_target,");
    PENDULUM_CHECK(sent_after <= sent_while_moving + 1);
    PENDULUM_CHECK(fixture.port->count_written("set_target," + std::to_string(sent_after) +
                                               ",0.0500\n") == 1);
    run_frames(fixture, controller, "", now + 0.5, now + 1.0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == sent_after);
    PENDULUM_CHECK_NEAR(controller.target_meters(), 0.05, kTolerance);
}

void test_slider_target_is_clamped_to_the_limit() {
    Fixture fixture;
    CartController controller;
    controller.request_target(2.0);
    PENDULUM_CHECK_NEAR(controller.target_meters(), kTargetLimitMeters, kTolerance);
    run_frames(fixture, controller, "stabilize", 0.0, 0.2);
    PENDULUM_CHECK(fixture.port->count_written("set_target,1,0.3780\n") == 1);
}

void test_held_key_moves_the_target_in_hold_upright() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "stabilize", 0.0, 1.0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") >= 18);
    PENDULUM_CHECK_NEAR(controller.target_meters(), 0.99 * kHoldTargetSpeedMetersPerSecond, 0.01);
    controller.set_hold_direction(HoldDirection::None);
    const double held_target = controller.target_meters();
    run_frames(fixture, controller, "", 1.0, 1.5);
    PENDULUM_CHECK_NEAR(controller.target_meters(), held_target, kTolerance);
}

void test_target_request_in_idle_stops_a_running_drive_first() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "idle", 0.0, 0.3);
    PENDULUM_CHECK(controller.is_driving());
    controller.request_target(0.0);
    run_frames(fixture, controller, "", 0.3, 0.4);
    PENDULUM_CHECK(!controller.is_driving());
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") >= 1);
}

void test_blocked_link_sends_nothing() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    controller.request_target(0.1);
    run_frames(fixture, controller, "swing_up", 0.0, 0.5);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);

    // A target asked for while blocked does not fire later, when the mode changes.
    controller.set_hold_direction(HoldDirection::None);
    run_frames(fixture, controller, "idle", 0.5, 0.8);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);
}

void test_emergency_stop_blocks_motion_commands() {
    Fixture fixture;
    CartController controller;
    run_frames(fixture, controller, "idle", 0.0, 0.2);
    PENDULUM_CHECK(fixture.link->emergency_stop().has_value());
    controller.set_hold_direction(HoldDirection::Right);
    controller.request_target(0.2);
    run_frames(fixture, controller, "", 0.2, 0.6);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == 0);
    PENDULUM_CHECK(fixture.count_lines_starting_with("set_target,") == 0);
}

void test_mode_command_suppresses_drive_for_a_second() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "idle", 0.0, 0.3);
    PENDULUM_CHECK(controller.is_driving());

    controller.on_mode_command_sent(*fixture.link, 0.3);
    PENDULUM_CHECK(!controller.is_driving());
    const std::size_t drive_count = fixture.count_lines_starting_with("drive,");
    run_frames(fixture, controller, "", 0.3, 1.2); // telemetry still says idle
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") == drive_count);
    run_frames(fixture, controller, "", 1.2, 1.5);
    PENDULUM_CHECK(fixture.count_lines_starting_with("drive,") > drive_count);
}

void test_release_inputs_stops_the_drive() {
    Fixture fixture;
    CartController controller;
    controller.set_hold_direction(HoldDirection::Right);
    run_frames(fixture, controller, "idle", 0.0, 0.3);
    controller.release_inputs(*fixture.link);
    PENDULUM_CHECK(!controller.is_driving());
    PENDULUM_CHECK(fixture.port->written_lines.back().ends_with(",0.0000\n"));
}

void test_drive_speed_is_limited() {
    CartController controller;
    controller.set_drive_speed(5.0);
    PENDULUM_CHECK_NEAR(controller.drive_speed(), kDriveMaximumSpeedMetersPerSecond, kTolerance);
    controller.set_drive_speed(-1.0);
    PENDULUM_CHECK_NEAR(controller.drive_speed(), 0.0, kTolerance);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("end_fade_function", test_end_fade_function);
    run_test("target_shaping", test_target_shaping);
    run_test("soft_limit_warning", test_soft_limit_warning);
    run_test("availability_follows_mode", test_availability_follows_mode);
    run_test("unknown_mode_blocks", test_unknown_mode_blocks_cart_control);
    run_test("mode_command_resets_target", test_mode_command_resets_the_target_to_zero);
    run_test("held_key_drive_cadence", test_held_key_drives_at_the_mobile_cadence_and_stops_once);
    run_test("drive_fades_at_soft_limit", test_drive_fades_to_zero_at_the_soft_limit);
    run_test("slider_rate_limited", test_slider_target_is_rate_limited_and_last_value_goes_out);
    run_test("slider_clamped", test_slider_target_is_clamped_to_the_limit);
    run_test("held_key_moves_target", test_held_key_moves_the_target_in_hold_upright);
    run_test("target_request_stops_drive", test_target_request_in_idle_stops_a_running_drive_first);
    run_test("blocked_sends_nothing", test_blocked_link_sends_nothing);
    run_test("emergency_stop_blocks", test_emergency_stop_blocks_motion_commands);
    run_test("mode_command_suppresses_drive", test_mode_command_suppresses_drive_for_a_second);
    run_test("release_inputs", test_release_inputs_stops_the_drive);
    run_test("drive_speed_limited", test_drive_speed_is_limited);
    return pendulum::gui::testing::finish_tests();
}

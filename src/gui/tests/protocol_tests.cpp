#include <cmath>
#include <limits>
#include <numbers>
#include <string>

#include "core/device_line.h"
#include "core/protocol.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kTolerance = 1e-9;

const Telemetry* as_telemetry(const std::optional<DeviceLine>& line) {
    return line ? std::get_if<Telemetry>(&*line) : nullptr;
}

const Ack* as_ack(const std::optional<DeviceLine>& line) {
    return line ? std::get_if<Ack>(&*line) : nullptr;
}

void test_valid_telemetry() {
    const auto line = parse_device_line("0.1,-0.2,0.3,4.5");
    const Telemetry* telemetry = as_telemetry(line);
    PENDULUM_CHECK(telemetry != nullptr);
    if (telemetry == nullptr) {
        return;
    }
    PENDULUM_CHECK_NEAR(telemetry->cart_position_meters, 0.1, kTolerance);
    PENDULUM_CHECK_NEAR(telemetry->cart_velocity_meters_per_second, -0.2, kTolerance);
    PENDULUM_CHECK_NEAR(telemetry->rod_angle_radians, 0.3, kTolerance);
    PENDULUM_CHECK_NEAR(telemetry->rod_angular_velocity_radians_per_second, 4.5, kTolerance);
}

void test_telemetry_with_crlf_and_spaces() {
    PENDULUM_CHECK(as_telemetry(parse_device_line("0,0,0,0\r\n")) != nullptr);
    PENDULUM_CHECK(as_telemetry(parse_device_line(" 1.0 , 2.0 ,3.0, 4.0 ")) != nullptr);
    PENDULUM_CHECK(as_telemetry(parse_device_line("+1.0,-2,1e-2,0")) != nullptr);
}

void test_angle_wrapping() {
    constexpr double kPi = std::numbers::pi;
    const auto three_quarter_turn = parse_device_line("0,0,4.71238898038469,0"); // 3 pi / 2
    PENDULUM_CHECK(as_telemetry(three_quarter_turn) != nullptr);
    PENDULUM_CHECK_NEAR(as_telemetry(three_quarter_turn)->rod_angle_radians, -kPi / 2.0, 1e-6);
    PENDULUM_CHECK_NEAR(wrap_radians(-kPi), kPi, kTolerance); // range is (-pi, pi]
    PENDULUM_CHECK_NEAR(wrap_radians(kPi), kPi, kTolerance);
    PENDULUM_CHECK_NEAR(wrap_radians(-3.0 * kPi / 2.0), kPi / 2.0, kTolerance);
    PENDULUM_CHECK_NEAR(wrap_radians(0.0), 0.0, kTolerance);
}

void test_bad_telemetry_is_rejected() {
    PENDULUM_CHECK(!parse_device_line("1,2,3"));
    PENDULUM_CHECK(!parse_device_line("1,2,3,4,5"));
    PENDULUM_CHECK(!parse_device_line("1,2,x,4"));
    PENDULUM_CHECK(!parse_device_line("1,2,,4"));
    PENDULUM_CHECK(!parse_device_line("1,2,3,nan"));
    PENDULUM_CHECK(!parse_device_line("1,2,3,inf"));
    PENDULUM_CHECK(!parse_device_line("1,-inf,3,4"));
    PENDULUM_CHECK(!parse_device_line("1,2,3,4abc"));
    PENDULUM_CHECK(!parse_device_line(""));
    PENDULUM_CHECK(!parse_device_line("\r\n"));
}

void test_ack_lines() {
    const auto accepted = parse_device_line("ack,12,1");
    PENDULUM_CHECK(as_ack(accepted) != nullptr);
    PENDULUM_CHECK(as_ack(accepted)->id == 12);
    PENDULUM_CHECK(as_ack(accepted)->is_accepted);
    PENDULUM_CHECK(as_ack(accepted)->reason.empty());

    const auto plus_id = parse_device_line("ack,+5,1");
    PENDULUM_CHECK(as_ack(plus_id) != nullptr);
    PENDULUM_CHECK(as_ack(plus_id)->id == 5);

    const auto rejected = parse_device_line("ack,7,0,out of range, too far\r\n");
    PENDULUM_CHECK(as_ack(rejected) != nullptr);
    PENDULUM_CHECK(as_ack(rejected)->id == 7);
    PENDULUM_CHECK(!as_ack(rejected)->is_accepted);
    PENDULUM_CHECK(as_ack(rejected)->reason == "out of range, too far");

    const auto rejected_without_reason = parse_device_line("ack,3,0");
    PENDULUM_CHECK(as_ack(rejected_without_reason) != nullptr);
    PENDULUM_CHECK(as_ack(rejected_without_reason)->reason.empty());
}

void test_bad_ack_is_rejected() {
    PENDULUM_CHECK(!parse_device_line("ack"));
    PENDULUM_CHECK(!parse_device_line("ack,5"));
    PENDULUM_CHECK(!parse_device_line("ack,x,1"));
    PENDULUM_CHECK(!parse_device_line("ack,5,2"));
    PENDULUM_CHECK(!parse_device_line("ack,5,yes"));
}

void test_mode_and_fault_lines() {
    const auto mode = parse_device_line("mode,swing_up");
    PENDULUM_CHECK(mode && std::holds_alternative<ModeLine>(*mode));
    PENDULUM_CHECK(std::get<ModeLine>(*mode).mode == PendulumMode::SwingUp);
    PENDULUM_CHECK(!parse_device_line("mode,flying"));
    PENDULUM_CHECK(!parse_device_line("mode"));
    PENDULUM_CHECK(!parse_device_line("mode,idle,extra"));

    const auto fault = parse_device_line("fault,limit_switch\r");
    PENDULUM_CHECK(fault && std::holds_alternative<FaultLine>(*fault));
    PENDULUM_CHECK(std::get<FaultLine>(*fault).name == "limit_switch");
    PENDULUM_CHECK(!parse_device_line("fault,"));
    PENDULUM_CHECK(!parse_device_line("fault"));
}

void test_unknown_tag_is_rejected() {
    PENDULUM_CHECK(!parse_device_line("hello,1,2,3"));
    PENDULUM_CHECK(!parse_device_line("heartbeat"));
}

void test_command_encoding() {
    PENDULUM_CHECK((Command{.id = 1, .kind = CommandKind::SwingUp}.encode()) == "swing_up,1\n");
    PENDULUM_CHECK((Command{.id = 2, .kind = CommandKind::HoldUpright}.encode()) ==
                   "hold_upright,2\n");
    PENDULUM_CHECK((Command{.id = 3, .kind = CommandKind::Idle}.encode()) == "idle,3\n");
    PENDULUM_CHECK((Command{.id = 4, .kind = CommandKind::EmergencyStop}.encode()) ==
                   "emergency_stop,4\n");
    PENDULUM_CHECK(kHeartbeatLine == "heartbeat\n");
}

void test_command_value_formatting() {
    const auto target = [](double meters) {
        return Command{.id = 5, .kind = CommandKind::SetTarget, .target_cart_position_meters = meters}
            .encode();
    };
    PENDULUM_CHECK(target(0.12346) == "set_target,5,0.1235\n");
    PENDULUM_CHECK(target(-0.25) == "set_target,5,-0.2500\n");
    PENDULUM_CHECK(target(-0.00001) == "set_target,5,0.0000\n"); // never "-0.0000"
    PENDULUM_CHECK(target(-0.0) == "set_target,5,0.0000\n");

    const auto drive = [](double speed) {
        return Command{.id = 6, .kind = CommandKind::Drive, .drive_velocity_meters_per_second = speed}
            .encode();
    };
    PENDULUM_CHECK(drive(0.3) == "drive,6,0.3000\n");
    PENDULUM_CHECK(drive(-0.00004) == "drive,6,0.0000\n");

    PENDULUM_CHECK((Command{.id = 7, .kind = CommandKind::SetController,
                            .controller = ControllerKind::Manual}
                        .encode()) == "set_controller,7,manual\n");
    PENDULUM_CHECK((Command{.id = 8, .kind = CommandKind::SetController,
                            .controller = ControllerKind::Rl}
                        .encode()) == "set_controller,8,rl\n");
}

void test_limits_match_the_protocol() {
    PENDULUM_CHECK_NEAR(kTargetLimitMeters, 0.378, kTolerance);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("valid telemetry", test_valid_telemetry);
    run_test("telemetry with crlf and spaces", test_telemetry_with_crlf_and_spaces);
    run_test("angle wrapping", test_angle_wrapping);
    run_test("bad telemetry is rejected", test_bad_telemetry_is_rejected);
    run_test("ack lines", test_ack_lines);
    run_test("bad ack is rejected", test_bad_ack_is_rejected);
    run_test("mode and fault lines", test_mode_and_fault_lines);
    run_test("unknown tag is rejected", test_unknown_tag_is_rejected);
    run_test("command encoding", test_command_encoding);
    run_test("command value formatting", test_command_value_formatting);
    run_test("limits match the protocol", test_limits_match_the_protocol);
    return pendulum::gui::testing::finish_tests();
}

// Checks the wire format and the command confirmation rules without a GUI or a device.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "../app/command_session.h"
#include "../app/protocol.h"

using namespace pendulum::gui;
using namespace std::chrono_literals;

namespace {
int failure_count = 0;

void check(bool condition, const char* description) {
    if (!condition) {
        std::printf("FAIL: %s\n", description);
        ++failure_count;
    }
}

SystemStatus status_in(DeviceState state, ControllerMode mode = ControllerMode::Lqr) {
    SystemStatus status{};
    status.device_state = state;
    status.controller_mode = mode;
    return status;
}

void test_parser() {
    const auto status = parse_telemetry_line("0.1,-0.2,0.03,-0.4,0.25,1,2");
    check(status.has_value(), "a valid 7-field line parses");
    if (status) {
        check(status->cart_position_meters == 0.1, "x");
        check(status->cart_velocity_meters_per_second == -0.2, "x_dot");
        check(status->rod_angle_radians == 0.03, "theta");
        check(status->rod_angular_velocity_radians_per_second == -0.4, "theta_dot");
        check(status->target_position_meters == 0.25, "target");
        check(status->controller_mode == ControllerMode::Lqr, "method");
        check(status->device_state == DeviceState::Balancing, "state");
    }

    const auto wrapped = parse_telemetry_line("0,0,6.5,0,0,0,0");
    check(wrapped && wrapped->rod_angle_radians < 0.3 && wrapped->rod_angle_radians > 0.2,
          "theta is wrapped to (-pi, pi]");

    check(!parse_telemetry_line("0.1,-0.2,0.03,-0.4").has_value(), "the old 4-field line is dropped");
    check(!parse_telemetry_line("0,0,0,0,0,1,2,9").has_value(), "8 fields are dropped");
    check(!parse_telemetry_line("0,0,0,0,0,1").has_value(), "6 fields are dropped");
    check(!parse_telemetry_line("0,0,nan,0,0,1,2").has_value(), "NaN is dropped");
    check(!parse_telemetry_line("0,0,inf,0,0,1,2").has_value(), "infinity is dropped");
    check(!parse_telemetry_line("0,0,0,0,0,2,2").has_value(), "method 2 (manual) is dropped");
    check(!parse_telemetry_line("0,0,0,0,0,1,4").has_value(), "state 4 is dropped");
    check(!parse_telemetry_line("0,0,0,0,0,1.0,2").has_value(), "a non-integer code is dropped");
    check(!parse_telemetry_line("0,0,x,0,0,1,2").has_value(), "a non-number is dropped");
    check(!parse_telemetry_line("0,,0,0,0,1,2").has_value(), "an empty field is dropped");
    check(!parse_telemetry_line("").has_value(), "an empty line is dropped");
}

void test_commands() {
    check(make_controller_command(ControllerMode::Rl) == "C,0\n", "C,0 for RL");
    check(make_controller_command(ControllerMode::Lqr) == "C,1\n", "C,1 for LQR");
    check(kStartCommand == "S\n" && kResetCommand == "R\n", "S and R");
}

void test_session() {
    std::vector<std::string> sent;
    CommandSession session{[&sent](std::string_view line) { sent.emplace_back(line); }};
    auto now = CommandSession::Clock::time_point{} + 10s;

    session.update(std::nullopt, now);
    check(session.start_blocked_reason() != nullptr, "Start is blocked without telemetry");
    session.request_start(now);
    check(sent.empty(), "a blocked Start sends nothing");

    session.update(status_in(DeviceState::Balancing), now);
    check(session.start_blocked_reason() != nullptr, "Start is blocked while balancing");
    check(session.controller_blocked_reason() != nullptr, "C is blocked while balancing");

    session.update(status_in(DeviceState::Fault), now);
    check(session.start_blocked_reason() != nullptr, "Start is blocked in a fault");

    session.update(status_in(DeviceState::Idle), now);
    session.request_start(now);
    check(sent.size() == 1 && sent.back() == "S\n", "Start sends S in idle");
    session.update(status_in(DeviceState::SwingUp), now + 100ms);
    check(session.feedback()->result == CommandResult::Done, "Start is confirmed by swing-up");

    session.update(status_in(DeviceState::Idle, ControllerMode::Lqr), now);
    session.request_controller(ControllerMode::Rl, now);
    check(sent.back() == "C,0\n", "RL sends C,0");
    session.update(status_in(DeviceState::Idle, ControllerMode::Lqr), now + 999ms);
    check(session.feedback()->result == CommandResult::Sent, "C waits up to 1 s");
    session.update(status_in(DeviceState::Idle, ControllerMode::Lqr), now + 1000ms);
    check(session.feedback()->result == CommandResult::NoConfirmation,
          "C without the method change reports no confirmation");

    sent.clear();
    session.update(status_in(DeviceState::Balancing), now);
    session.request_reset(now);
    check(sent.size() == 1 && sent.back() == "R\n", "Reset is sent while balancing");
    session.update(status_in(DeviceState::Balancing), now + 199ms);
    check(sent.size() == 1, "no resend before 200 ms");
    session.update(status_in(DeviceState::Balancing), now + 200ms);
    check(sent.size() == 2, "R is resent after 200 ms");
    session.update(status_in(DeviceState::Idle), now + 250ms);
    check(session.feedback()->result == CommandResult::Done, "Reset is confirmed by idle");
    session.update(status_in(DeviceState::Idle), now + 1000ms);
    check(sent.size() == 2, "no resend after the confirmation");

    sent.clear();
    session.request_reset(now);
    for (int step = 1; step <= 20; ++step) {
        session.update(std::nullopt, now + step * 200ms);
    }
    check(sent.size() == 10, "Reset is sent at most 10 times");
    check(session.feedback()->result == CommandResult::Failed, "Reset fails after 10 sends");
}
} // namespace

int main() {
    test_parser();
    test_commands();
    test_session();
    if (failure_count == 0) {
        std::printf("All protocol tests passed\n");
    }
    return failure_count == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

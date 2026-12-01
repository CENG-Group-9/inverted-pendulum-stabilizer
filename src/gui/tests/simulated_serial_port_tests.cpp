#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include "core/device_line.h"
#include "core/line_splitter.h"
#include "core/pendulum_link.h"
#include "core/simulated_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kTickSeconds = 0.02;
constexpr std::size_t kReadBufferSize = 4096;
constexpr double kHangingAngleRadians = 3.1066; // 178 degrees
constexpr double kStartClockSeconds = 100.0;

// A hand-driven clock so every test is deterministic.
struct FakeClock {
    double now_seconds{kStartClockSeconds};
    SimulatedSerialPort::Clock as_function() {
        return [this] { return now_seconds; };
    }
};

// Reads everything the port has ready and splits it into lines.
std::vector<std::string> read_lines(SimulatedSerialPort& port, LineSplitter& splitter) {
    std::array<char, kReadBufferSize> buffer{};
    std::vector<std::string> lines;
    while (true) {
        const std::optional<std::size_t> byte_count = port.read_some(buffer, 0.0);
        PENDULUM_CHECK(byte_count.has_value());
        if (!byte_count || *byte_count == 0) {
            return lines;
        }
        for (std::string& line : splitter.feed(std::string_view{buffer.data(), *byte_count})) {
            lines.push_back(std::move(line));
        }
    }
}

bool contains_line(const std::vector<std::string>& lines, const std::string& wanted) {
    return std::ranges::find(lines, wanted) != lines.end();
}

void test_only_the_simulation_port_name_opens() {
    FakeClock clock;
    SimulatedSerialPort port{clock.as_function()};
    std::array<char, 8> buffer{};
    PENDULUM_CHECK(!port.open("COM3"));
    PENDULUM_CHECK(!port.is_open());
    PENDULUM_CHECK(!port.read_some(buffer, 0.0).has_value());
    PENDULUM_CHECK(!port.write_all("idle,1\n"));
    PENDULUM_CHECK(port.open(kSimulationPortName));
    PENDULUM_CHECK(port.is_open());
    port.close();
    PENDULUM_CHECK(!port.is_open());
    PENDULUM_CHECK(!port.read_some(buffer, 0.0).has_value());
}

void test_telemetry_comes_at_fifty_hertz_in_the_device_format() {
    FakeClock clock;
    SimulatedSerialPort port{clock.as_function()};
    PENDULUM_CHECK(port.open(kSimulationPortName));
    LineSplitter splitter;
    std::vector<std::string> lines = read_lines(port, splitter);
    PENDULUM_CHECK(lines == std::vector<std::string>{"mode,idle"}); // nothing has elapsed yet

    clock.now_seconds += 1.0;
    lines = read_lines(port, splitter);
    int telemetry_count{0};
    for (const std::string& line : lines) {
        const std::optional<DeviceLine> parsed = parse_device_line(line);
        PENDULUM_CHECK(parsed.has_value());
        if (parsed && std::holds_alternative<Telemetry>(*parsed)) {
            ++telemetry_count;
            const Telemetry& telemetry = std::get<Telemetry>(*parsed);
            PENDULUM_CHECK_NEAR(std::abs(telemetry.rod_angle_radians), kHangingAngleRadians, 0.05);
        }
        // Four comma-separated values with four decimals.
        PENDULUM_CHECK(std::ranges::count(line, ',') == 3);
        PENDULUM_CHECK(line.size() - line.rfind('.') == 5);
    }
    PENDULUM_CHECK(telemetry_count == 50);
}

void test_catch_up_is_capped_after_a_long_pause() {
    FakeClock clock;
    SimulatedSerialPort port{clock.as_function()};
    PENDULUM_CHECK(port.open(kSimulationPortName));
    LineSplitter splitter;
    (void)read_lines(port, splitter);
    clock.now_seconds += 100.0;
    const std::vector<std::string> lines = read_lines(port, splitter);
    PENDULUM_CHECK(lines.size() <= 51);
    PENDULUM_CHECK(lines.size() >= 49);
    clock.now_seconds += kTickSeconds;
    PENDULUM_CHECK(read_lines(port, splitter).size() == 1); // back to the normal pace
}

void test_commands_are_acked_and_malformed_lines_get_no_answer() {
    FakeClock clock;
    SimulatedSerialPort port{clock.as_function()};
    PENDULUM_CHECK(port.open(kSimulationPortName));
    LineSplitter splitter;
    (void)read_lines(port, splitter);

    PENDULUM_CHECK(port.write_all("garbage\nset_target,1\nswing_up\n0.1,0.2,0.3,0.4\nheartbeat\n"));
    PENDULUM_CHECK(read_lines(port, splitter).empty());

    PENDULUM_CHECK(port.write_all("set_controller,5,rl\nset_controller,6,manual\n"));
    std::vector<std::string> lines = read_lines(port, splitter);
    PENDULUM_CHECK(contains_line(lines, "ack,5,0,RL policy not available in simulation"));
    PENDULUM_CHECK(contains_line(lines, "ack,6,1"));

    // A command split across two writes still works.
    PENDULUM_CHECK(port.write_all("swing_"));
    PENDULUM_CHECK(read_lines(port, splitter).empty());
    PENDULUM_CHECK(port.write_all("up,7\n"));
    lines = read_lines(port, splitter);
    PENDULUM_CHECK(contains_line(lines, "ack,7,0,manual_controller")); // manual never balances

    PENDULUM_CHECK(port.write_all("set_controller,8,lqr\nswing_up,9\n"));
    lines = read_lines(port, splitter);
    PENDULUM_CHECK(contains_line(lines, "ack,9,1"));
    PENDULUM_CHECK(contains_line(lines, "mode,swing_up"));
    PENDULUM_CHECK(port.simulator().mode() == PendulumMode::SwingUp);
}

void test_reopening_starts_a_fresh_rig() {
    FakeClock clock;
    SimulatedSerialPort port{clock.as_function()};
    PENDULUM_CHECK(port.open(kSimulationPortName));
    PENDULUM_CHECK(port.write_all("swing_up,1\n"));
    PENDULUM_CHECK(port.simulator().mode() == PendulumMode::SwingUp);
    port.close();
    PENDULUM_CHECK(port.open(kSimulationPortName));
    PENDULUM_CHECK(port.simulator().mode() == PendulumMode::Idle);
    LineSplitter splitter;
    PENDULUM_CHECK(read_lines(port, splitter) == std::vector<std::string>{"mode,idle"});
}

// Drives the link like the app does: one poll per 20 ms frame of the fake clock.
void poll_for(PendulumLink& link, FakeClock& clock, double duration_seconds) {
    const int frame_count = static_cast<int>(duration_seconds / kTickSeconds + 0.5);
    for (int frame = 0; frame < frame_count; ++frame) {
        clock.now_seconds += kTickSeconds;
        link.poll(clock.now_seconds);
    }
}

void test_link_end_to_end_swing_up_reaches_stabilize() {
    FakeClock clock;
    PendulumLink link{std::make_unique<SimulatedSerialPort>(clock.as_function())};
    PENDULUM_CHECK(!link.connect("COM3"));
    PENDULUM_CHECK(link.connect(kSimulationPortName));
    PENDULUM_CHECK(link.state() == LinkState::Open);

    poll_for(link, clock, 0.5);
    PENDULUM_CHECK(link.state() == LinkState::Receiving);
    PENDULUM_CHECK(link.mode() == PendulumMode::Idle);
    PENDULUM_CHECK(link.latest_telemetry().has_value());
    PENDULUM_CHECK_NEAR(std::abs(link.latest_telemetry()->rod_angle_radians), kHangingAngleRadians,
                        0.05);

    // set_controller: rl is rejected with the reason, manual then lqr are confirmed.
    PENDULUM_CHECK(link.send_set_controller(ControllerKind::Rl).has_value());
    poll_for(link, clock, 0.1);
    PENDULUM_CHECK(link.last_command_result().has_value());
    PENDULUM_CHECK(link.last_command_result()->outcome == CommandOutcome::Rejected);
    PENDULUM_CHECK(link.last_command_result()->reason == "RL policy not available in simulation");
    PENDULUM_CHECK(!link.confirmed_controller().has_value());
    PENDULUM_CHECK(link.send_set_controller(ControllerKind::Manual).has_value());
    poll_for(link, clock, 0.1);
    PENDULUM_CHECK(link.confirmed_controller() == ControllerKind::Manual);
    PENDULUM_CHECK(link.send_set_controller(ControllerKind::Lqr).has_value());
    poll_for(link, clock, 0.1);
    PENDULUM_CHECK(link.confirmed_controller() == ControllerKind::Lqr);

    PENDULUM_CHECK(link.send(CommandKind::SwingUp).has_value());
    poll_for(link, clock, 0.1);
    PENDULUM_CHECK(link.last_command_result()->outcome == CommandOutcome::Accepted);
    PENDULUM_CHECK(link.last_command_result()->kind == CommandKind::SwingUp);
    PENDULUM_CHECK(link.mode() == PendulumMode::SwingUp);

    bool is_stabilizing = false;
    for (int frame = 0; frame < 600 && !is_stabilizing; ++frame) { // up to 12 s
        poll_for(link, clock, kTickSeconds);
        is_stabilizing = link.mode() == PendulumMode::Stabilize;
    }
    PENDULUM_CHECK(is_stabilizing);
    PENDULUM_CHECK(link.state() == LinkState::Receiving);
    PENDULUM_CHECK(!link.last_fault().has_value());

    // The balanced rod stays up while the link keeps sending heartbeats.
    poll_for(link, clock, 5.0);
    PENDULUM_CHECK(link.mode() == PendulumMode::Stabilize);
    PENDULUM_CHECK(std::abs(link.latest_telemetry()->rod_angle_radians) < 0.2);

    // The emergency stop goes through the same path and is acked.
    PENDULUM_CHECK(link.emergency_stop().has_value());
    poll_for(link, clock, 0.3);
    PENDULUM_CHECK(link.emergency_stop_status() == EmergencyStopStatus::Acknowledged);
    PENDULUM_CHECK(link.mode() == PendulumMode::EmergencyStop);
    PENDULUM_CHECK(link.send(CommandKind::Idle).has_value());
    poll_for(link, clock, 0.2);
    PENDULUM_CHECK(link.mode() == PendulumMode::Idle);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("port name", test_only_the_simulation_port_name_opens);
    run_test("telemetry format", test_telemetry_comes_at_fifty_hertz_in_the_device_format);
    run_test("catch-up cap", test_catch_up_is_capped_after_a_long_pause);
    run_test("acks and malformed", test_commands_are_acked_and_malformed_lines_get_no_answer);
    run_test("reopen", test_reopening_starts_a_fresh_rig);
    run_test("link end to end", test_link_end_to_end_swing_up_reaches_stabilize);
    return pendulum::gui::testing::finish_tests();
}

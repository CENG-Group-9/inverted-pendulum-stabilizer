#include <memory>
#include <string>
#include <vector>

#include "core/command_line_options.h"
#include "core/pendulum_link.h"
#include "core/sim_script.h"
#include "core/simulated_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kFrameSeconds = 0.016;

void test_options_default_to_a_normal_start() {
    const CommandLineOptions options = parse_command_line({});
    PENDULUM_CHECK(options.is_valid());
    PENDULUM_CHECK(!options.screenshot_path && !options.should_simulate &&
                   !options.should_run_swing_up_script);
    PENDULUM_CHECK(options.frame_count == CommandLineOptions::kDefaultFrameCount);
}

void test_options_parse_the_flags() {
    const CommandLineOptions options = parse_command_line(
        {"--simulate", "--sim-script", "swing_up", "--screenshot", "a.png", "--frames", "900"});
    PENDULUM_CHECK(options.is_valid());
    PENDULUM_CHECK(options.should_simulate && options.should_run_swing_up_script);
    PENDULUM_CHECK(options.screenshot_path == "a.png");
    PENDULUM_CHECK(options.frame_count == 900);
}

void test_options_reject_bad_input() {
    PENDULUM_CHECK(!parse_command_line({"--frames", "0"}).is_valid());
    PENDULUM_CHECK(!parse_command_line({"--frames", "x"}).is_valid());
    PENDULUM_CHECK(!parse_command_line({"--screenshot"}).is_valid());
    PENDULUM_CHECK(!parse_command_line({"--unknown"}).is_valid());
    PENDULUM_CHECK(!parse_command_line({"--simulate", "--sim-script", "spin"}).is_valid());
    PENDULUM_CHECK(!parse_command_line({"--sim-script", "swing_up"}).is_valid()); // needs --simulate
}

void test_script_selects_lqr_then_swings_up() {
    double now_seconds{50.0};
    PendulumLink link{std::make_unique<SimulatedSerialPort>([&now_seconds] { return now_seconds; })};
    PENDULUM_CHECK(link.connect(kSimulationPortName, now_seconds));
    SimScript script;
    bool has_swung_up = false;
    for (int frame = 0; frame < 3000 && !has_swung_up; ++frame) {
        now_seconds += kFrameSeconds;
        link.poll(now_seconds);
        script.update(link, now_seconds);
        has_swung_up = link.mode() == PendulumMode::SwingUp || link.mode() == PendulumMode::Stabilize;
    }
    PENDULUM_CHECK(has_swung_up);
    PENDULUM_CHECK(script.is_done());
    PENDULUM_CHECK(link.confirmed_controller() == ControllerKind::Lqr);
    bool is_balancing = false;
    for (int frame = 0; frame < 3000 && !is_balancing; ++frame) {
        now_seconds += kFrameSeconds;
        link.poll(now_seconds);
        script.update(link, now_seconds);
        is_balancing = link.mode() == PendulumMode::Stabilize;
    }
    PENDULUM_CHECK(is_balancing);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("default options", test_options_default_to_a_normal_start);
    run_test("parse flags", test_options_parse_the_flags);
    run_test("bad options", test_options_reject_bad_input);
    run_test("script", test_script_selects_lqr_then_swings_up);
    return pendulum::gui::testing::finish_tests();
}

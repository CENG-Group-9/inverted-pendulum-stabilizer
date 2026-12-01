#pragma once
#include <optional>
#include <string>
#include <vector>

namespace pendulum::gui {
// Developer flags for visual checks; without them the app starts as usual.
//   --screenshot <path.png>  render --frames N frames (default 120), save a PNG, exit 0
//   --simulate               connect to the built-in "Simulation" port at startup (never a real one)
//   --sim-script swing_up    with --simulate: select lqr and, once acked, send swing_up
struct CommandLineOptions {
    static constexpr int kDefaultFrameCount = 120;

    std::optional<std::string> screenshot_path;
    int frame_count{kDefaultFrameCount};
    bool should_simulate{false};
    bool should_run_swing_up_script{false};
    std::string error; // set when an argument is unknown or malformed

    [[nodiscard]] bool is_valid() const { return error.empty(); }
};

[[nodiscard]] CommandLineOptions parse_command_line(const std::vector<std::string>& arguments);
} // namespace pendulum::gui

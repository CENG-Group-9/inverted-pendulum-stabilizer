#include "core/command_line_options.h"

#include <charconv>
#include <system_error>

namespace pendulum::gui {
namespace {
constexpr int kMaximumFrameCount = 100000;

std::optional<int> parse_positive_int(const std::string& text) {
    int value{0};
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (text.empty() || result.ec != std::errc{} || result.ptr != text.data() + text.size() ||
        value < 1 || value > kMaximumFrameCount) {
        return std::nullopt;
    }
    return value;
}
} // namespace

CommandLineOptions parse_command_line(const std::vector<std::string>& arguments) {
    CommandLineOptions options;
    for (std::size_t index = 0; index < arguments.size() && options.is_valid(); ++index) {
        const std::string& argument = arguments[index];
        const bool has_value = index + 1 < arguments.size();
        if (argument == "--simulate") {
            options.should_simulate = true;
        } else if (argument == "--screenshot" && has_value) {
            options.screenshot_path = arguments[++index];
        } else if (argument == "--frames" && has_value) {
            const std::optional<int> frame_count = parse_positive_int(arguments[++index]);
            if (frame_count) {
                options.frame_count = *frame_count;
            } else {
                options.error = "--frames needs a whole number from 1 to 100000";
            }
        } else if (argument == "--sim-script" && has_value) {
            if (arguments[++index] == "swing_up") {
                options.should_run_swing_up_script = true;
            } else {
                options.error = "--sim-script only knows: swing_up";
            }
        } else {
            options.error = "Unknown or incomplete argument: " + argument;
        }
    }
    if (options.should_run_swing_up_script && !options.should_simulate && options.is_valid()) {
        options.error = "--sim-script needs --simulate";
    }
    return options;
}
} // namespace pendulum::gui

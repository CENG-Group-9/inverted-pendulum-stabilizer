#include "core/gui_settings.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <sstream>

#include "core/recordings_folder.h"

namespace pendulum::gui {
namespace {
constexpr std::string_view kPortKey = "last_port";
constexpr std::string_view kControllerKey = "last_controller";
constexpr std::array<ControllerKind, 3> kControllers{ControllerKind::Lqr, ControllerKind::Rl,
                                                     ControllerKind::Manual};

std::string_view trimmed(std::string_view text) {
    constexpr std::string_view kWhitespace = " \t\r\n";
    const std::size_t first = text.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    return text.substr(first, text.find_last_not_of(kWhitespace) - first + 1);
}

std::optional<ControllerKind> controller_from_wire_name(std::string_view name) {
    const auto found = std::ranges::find_if(
        kControllers, [name](ControllerKind controller) { return wire_name(controller) == name; });
    return found == kControllers.end() ? std::nullopt : std::optional<ControllerKind>{*found};
}
} // namespace

GuiSettings parse_gui_settings(std::string_view text) {
    GuiSettings settings;
    std::istringstream lines{std::string{text}};
    std::string line;
    while (std::getline(lines, line)) {
        const std::size_t separator = line.find('=');
        if (separator == std::string::npos) {
            continue;
        }
        const std::string_view key = trimmed(std::string_view{line}.substr(0, separator));
        const std::string_view value = trimmed(std::string_view{line}.substr(separator + 1));
        if (key == kPortKey) {
            settings.last_port_name = std::string{value};
        } else if (key == kControllerKey) {
            settings.last_controller = controller_from_wire_name(value);
        }
    }
    return settings;
}

std::string format_gui_settings(const GuiSettings& settings) {
    std::string text;
    if (!settings.last_port_name.empty()) {
        text += std::string{kPortKey} + "=" + settings.last_port_name + "\n";
    }
    if (settings.last_controller) {
        text += std::string{kControllerKey} + "=" +
                std::string{wire_name(*settings.last_controller)} + "\n";
    }
    return text;
}

GuiSettings load_gui_settings(const std::filesystem::path& file_path) {
    std::ifstream file{file_path, std::ios::in | std::ios::binary};
    if (!file) {
        return {};
    }
    std::ostringstream content;
    content << file.rdbuf();
    return parse_gui_settings(content.str());
}

std::string save_gui_settings(const std::filesystem::path& file_path, const GuiSettings& settings) {
    return write_text_file(file_path, format_gui_settings(settings));
}
} // namespace pendulum::gui

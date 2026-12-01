#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

#include "core/protocol.h"

namespace pendulum::gui {
// Next to imgui.ini, in the working directory.
inline constexpr const char* kGuiSettingsFileName = "pendulum_gui_settings.txt";

// What the GUI remembers between runs. Remembering never sends anything: the values only
// pre-select a port and show a hint.
struct GuiSettings {
    std::string last_port_name; // empty when none
    std::optional<ControllerKind> last_controller;

    [[nodiscard]] bool operator==(const GuiSettings&) const = default;
};

// "key=value" lines; unknown keys, bad values and malformed lines are ignored.
[[nodiscard]] GuiSettings parse_gui_settings(std::string_view text);
[[nodiscard]] std::string format_gui_settings(const GuiSettings& settings);

// Defaults when the file is missing or unreadable.
[[nodiscard]] GuiSettings load_gui_settings(const std::filesystem::path& file_path);
// Returns an error text, empty on success.
[[nodiscard]] std::string save_gui_settings(const std::filesystem::path& file_path,
                                            const GuiSettings& settings);
} // namespace pendulum::gui

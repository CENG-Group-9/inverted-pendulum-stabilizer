#include <filesystem>
#include <string>

#include "core/gui_settings.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
void test_round_trip() {
    GuiSettings settings;
    settings.last_port_name = "COM7";
    settings.last_controller = ControllerKind::Manual;
    PENDULUM_CHECK(parse_gui_settings(format_gui_settings(settings)) == settings);

    GuiSettings empty;
    PENDULUM_CHECK(format_gui_settings(empty).empty());
    PENDULUM_CHECK(parse_gui_settings("") == empty);
}

void test_parse_ignores_bad_input() {
    const GuiSettings settings =
        parse_gui_settings("# comment\nnonsense\nunknown_key=1\nlast_controller=turbo\n"
                           "  last_port = /dev/ttyUSB0 \r\nlast_controller=rl\n=\n");
    PENDULUM_CHECK(settings.last_port_name == "/dev/ttyUSB0");
    PENDULUM_CHECK(settings.last_controller == ControllerKind::Rl);

    const GuiSettings invalid_controller = parse_gui_settings("last_controller=turbo\n");
    PENDULUM_CHECK(!invalid_controller.last_controller.has_value());
}

void test_file_round_trip_and_missing_file() {
    const std::filesystem::path folder =
        std::filesystem::temp_directory_path() / "pendulum_gui_settings_test";
    std::filesystem::remove_all(folder);
    const std::filesystem::path file_path = folder / "settings.txt";

    PENDULUM_CHECK(load_gui_settings(file_path) == GuiSettings{}); // missing file: defaults

    GuiSettings settings;
    settings.last_port_name = "COM3";
    settings.last_controller = ControllerKind::Lqr;
    PENDULUM_CHECK(save_gui_settings(file_path, settings).empty());
    PENDULUM_CHECK(load_gui_settings(file_path) == settings);
    std::filesystem::remove_all(folder);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("round_trip", test_round_trip);
    run_test("parse_ignores_bad_input", test_parse_ignores_bad_input);
    run_test("file_round_trip", test_file_round_trip_and_missing_file);
    return pendulum::gui::testing::finish_tests();
}

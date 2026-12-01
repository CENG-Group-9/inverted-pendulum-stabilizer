#include <string>
#include <vector>

#include "core/plot_export.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
std::vector<Telemetry> samples_every_second(int count) {
    std::vector<Telemetry> samples;
    for (int index = 0; index < count; ++index) {
        Telemetry sample;
        sample.time_seconds = static_cast<double>(index);
        sample.cart_position_meters = 0.01 * index;
        samples.push_back(sample);
    }
    return samples;
}

void test_window_selects_the_visible_samples() {
    const std::vector<Telemetry> samples = samples_every_second(30);
    const std::vector<Telemetry> window = select_visible_window(samples, 29.0, 10.0);
    PENDULUM_CHECK(window.size() == 11); // 19 .. 29 inclusive
    PENDULUM_CHECK(window.front().time_seconds == 19.0);
    PENDULUM_CHECK(window.back().time_seconds == 29.0);

    const std::vector<Telemetry> short_window = select_visible_window(samples, 29.0, 5.0);
    PENDULUM_CHECK(short_window.size() == 6);
}

void test_window_follows_a_frozen_end_time() {
    const std::vector<Telemetry> samples = samples_every_second(30);
    const std::vector<Telemetry> window = select_visible_window(samples, 12.5, 5.0);
    PENDULUM_CHECK(window.size() == 5); // 8 .. 12
    PENDULUM_CHECK(window.front().time_seconds == 8.0);
    PENDULUM_CHECK(window.back().time_seconds == 12.0);
}

void test_window_edge_cases() {
    PENDULUM_CHECK(select_visible_window({}, 10.0, 10.0).empty());
    const std::vector<Telemetry> samples = samples_every_second(5);
    PENDULUM_CHECK(select_visible_window(samples, 100.0, 10.0).empty());
    PENDULUM_CHECK(select_visible_window(samples, 4.0, 0.0).empty());
    PENDULUM_CHECK(select_visible_window(samples, 4.0, -1.0).empty());
    PENDULUM_CHECK(select_visible_window(samples, 4.0, 100.0).size() == 5);
}

void test_csv_has_header_and_one_row_per_sample() {
    Telemetry sample;
    sample.time_seconds = 12.5;
    sample.cart_position_meters = 0.25;
    sample.cart_velocity_meters_per_second = -0.1;
    sample.rod_angle_radians = 3.0;
    sample.rod_angular_velocity_radians_per_second = 0.5;
    const std::string text = plot_window_csv({sample, sample});
    PENDULUM_CHECK(text.starts_with(
        "time_seconds,cart_position_m,cart_velocity_mps,rod_angle_rad,rod_velocity_radps\n"));
    PENDULUM_CHECK(text.find("12.5000,0.25000,-0.10000,3.00000,0.50000\n") != std::string::npos);
    std::size_t line_count{0};
    for (const char character : text) {
        line_count += character == '\n' ? 1U : 0U;
    }
    PENDULUM_CHECK(line_count == 3);
    PENDULUM_CHECK(plot_window_csv({}).find('\n') == plot_window_csv({}).size() - 1); // header only
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("window_selection", test_window_selects_the_visible_samples);
    run_test("frozen_end_time", test_window_follows_a_frozen_end_time);
    run_test("window_edge_cases", test_window_edge_cases);
    run_test("csv", test_csv_has_header_and_one_row_per_sample);
    return pendulum::gui::testing::finish_tests();
}

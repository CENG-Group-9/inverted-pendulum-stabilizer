#include "core/plot_export.h"

#include <array>
#include <cstdio>

namespace pendulum::gui {
namespace {
constexpr std::size_t kRowBufferSize = 160;
constexpr const char* kHeaderLine =
    "time_seconds,cart_position_m,cart_velocity_mps,rod_angle_rad,rod_velocity_radps\n";
} // namespace

std::vector<Telemetry> select_visible_window(const std::vector<Telemetry>& samples,
                                             double end_seconds, double window_seconds) {
    std::vector<Telemetry> visible;
    if (window_seconds <= 0.0) {
        return visible;
    }
    const double start_seconds = end_seconds - window_seconds;
    for (const Telemetry& sample : samples) {
        if (sample.time_seconds >= start_seconds && sample.time_seconds <= end_seconds) {
            visible.push_back(sample);
        }
    }
    return visible;
}

std::string plot_window_csv(const std::vector<Telemetry>& samples) {
    std::string text{kHeaderLine};
    for (const Telemetry& sample : samples) {
        std::array<char, kRowBufferSize> row{};
        std::snprintf(row.data(), row.size(), "%.4f,%.5f,%.5f,%.5f,%.5f\n", sample.time_seconds,
                      sample.cart_position_meters, sample.cart_velocity_meters_per_second,
                      sample.rod_angle_radians, sample.rod_angular_velocity_radians_per_second);
        text += row.data();
    }
    return text;
}
} // namespace pendulum::gui

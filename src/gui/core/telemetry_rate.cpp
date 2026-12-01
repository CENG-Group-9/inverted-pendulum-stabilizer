#include "core/telemetry_rate.h"

#include <cstddef>

namespace pendulum::gui {
double telemetry_rate_hertz(const RingBuffer<Telemetry>& history, double now_seconds,
                            double window_seconds) {
    if (window_seconds <= 0.0) {
        return 0.0;
    }
    std::size_t sample_count{0};
    for (std::size_t index = history.size(); index > 0; --index) {
        if (now_seconds - history.at(index - 1).time_seconds > window_seconds) {
            break;
        }
        ++sample_count;
    }
    return static_cast<double>(sample_count) / window_seconds;
}
} // namespace pendulum::gui

#pragma once
#include <string>
#include <string_view>
#include <vector>

#include "core/protocol.h"

namespace pendulum::gui {
inline constexpr std::string_view kPlotFilePrefix = "plot_";

// The samples whose time lies in [end_seconds - window_seconds, end_seconds], in input order
// (oldest first). Empty for a non-positive window.
[[nodiscard]] std::vector<Telemetry> select_visible_window(const std::vector<Telemetry>& samples,
                                                           double end_seconds,
                                                           double window_seconds);

// CSV text: a header line, then one row per sample. time_seconds is the plot time axis.
[[nodiscard]] std::string plot_window_csv(const std::vector<Telemetry>& samples);
} // namespace pendulum::gui

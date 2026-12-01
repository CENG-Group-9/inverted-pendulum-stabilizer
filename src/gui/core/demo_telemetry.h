#pragma once
#include "core/protocol.h"

namespace pendulum::gui {
// Synthetic rig motion for running the GUI without hardware.
[[nodiscard]] Telemetry demo_telemetry(double elapsed_seconds);
[[nodiscard]] double demo_cart_acceleration_meters_per_second_squared(double elapsed_seconds);
} // namespace pendulum::gui

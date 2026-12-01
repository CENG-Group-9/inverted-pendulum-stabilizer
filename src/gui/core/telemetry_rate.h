#pragma once
#include "core/protocol.h"
#include "core/ring_buffer.h"

namespace pendulum::gui {
// Samples per second over the last window_seconds before now_seconds; 0 when the window is empty.
[[nodiscard]] double telemetry_rate_hertz(const RingBuffer<Telemetry>& history, double now_seconds,
                                          double window_seconds);
} // namespace pendulum::gui

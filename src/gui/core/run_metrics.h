#pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/protocol.h"
#include "core/session_data.h"

namespace pendulum::gui {
// A run is swing-up and/or stabilize between two idle phases. Samples and events must be in time order.

// The rod counts as caught when |angle| stays within this band for kCatchHoldSeconds.
inline constexpr double kCatchBandRadians = 0.2;
inline constexpr double kCatchHoldSeconds = 1.0;
// Settled in stabilize: |angle| and the distance to the target stay within these for kSettleHoldSeconds.
inline constexpr double kSettleAngleRadians = 0.05;
inline constexpr double kSettlePositionToleranceMeters = 0.02;
inline constexpr double kSettleHoldSeconds = 1.0;
// Samples further apart than this break a catch or settle hold.
inline constexpr double kMaximumHoldGapSeconds = 0.2;
// A fault line this soon after a fault mode still names that fault.
inline constexpr double kFaultNameWindowSeconds = 0.5;

enum class RunEnd { StillRunning, OperatorIdle, EmergencyStop, Fault, LinkClosed };

struct RunMetrics {
    std::optional<ControllerKind> controller; // confirmed by the device before the run started
    double start_time_seconds{0.0};
    double duration_seconds{0.0};
    // From the first swing-up until the rod is caught; unset when the run had no swing-up or never caught.
    std::optional<double> swing_up_seconds;
    // From the first stabilize until settled on the target; unset when it never settled.
    std::optional<double> settle_seconds;
    // Over all samples taken in stabilize mode; unset when there were none.
    std::optional<double> stabilized_rod_angle_rms_radians;
    double max_cart_position_meters{0.0}; // largest |x|, the rail use
    double max_cart_velocity_meters_per_second{0.0}; // largest |v|
    RunEnd end{RunEnd::StillRunning};
    std::string fault_name; // set when end is Fault
    std::size_t sample_count{0};
};

// One summary per metric: mean and best (smallest) over the runs that have the metric.
struct MetricSummary {
    std::size_t count{0};
    double mean{0.0};
    double best{0.0};
};

struct ControllerSummary {
    std::optional<ControllerKind> controller; // unset groups runs with no confirmed controller
    std::size_t run_count{0};
    std::size_t caught_count{0}; // runs that settled
    MetricSummary swing_up_seconds;
    MetricSummary settle_seconds;
    MetricSummary stabilized_rod_angle_rms_radians;
    MetricSummary max_cart_position_meters;
    MetricSummary max_cart_velocity_meters_per_second;
};

// Settling uses the target in force at each sample: the last accepted set_target, reset to 0
// when swing_up or hold_upright is accepted.
[[nodiscard]] std::vector<RunMetrics> compute_run_metrics(const SessionData& session);
// Groups in the order lqr, rl, manual, unknown; groups without runs are left out.
[[nodiscard]] std::vector<ControllerSummary>
summarize_by_controller(const std::vector<RunMetrics>& runs);

[[nodiscard]] std::string_view run_end_name(RunEnd end);
// "lqr", "rl", "manual" or "unknown".
[[nodiscard]] std::string_view controller_name_or_unknown(std::optional<ControllerKind> controller);
// CSV with a header line; empty cells for metrics a run does not have.
// A non-empty source adds a last column "source" ("simulation", "serial:<port>", "unknown").
[[nodiscard]] std::string run_metrics_to_csv(const std::vector<RunMetrics>& runs,
                                             std::string_view source = {});
} // namespace pendulum::gui

#include "core/run_metrics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <span>
#include <utility>
#include <variant>

namespace pendulum::gui {
namespace {
constexpr std::size_t kNumberBufferSize = 48;
constexpr const char* kUnknownFaultName = "unknown";

struct ModeSegment {
    PendulumMode mode{PendulumMode::Idle};
    double begin_seconds{0.0};
    double end_seconds{0.0};
};

// One run found in the events, before its samples are measured.
struct RunSpan {
    double start_seconds{0.0};
    double end_seconds{0.0};
    RunEnd end{RunEnd::StillRunning};
    std::string fault_name;
    std::optional<ControllerKind> controller;
    // The accepted target in force from each time on; the first entry is the run start.
    std::vector<std::pair<double, double>> target_changes;
    std::vector<ModeSegment> segments;
};

bool is_run_mode(PendulumMode mode) {
    return mode == PendulumMode::SwingUp || mode == PendulumMode::Stabilize;
}

// What the device was told and accepted; replayed from the events in order.
class DeviceMemory {
  public:
    void note_command(const Command& command) { sent_commands_.push_back(command); }

    // Returns the new target when the ack changed it.
    std::optional<double> note_ack(const Ack& ack) {
        if (!ack.is_accepted) {
            return std::nullopt;
        }
        // Ids restart at 1 after a reconnect, so the latest command with the id is the one.
        const auto sent = std::ranges::find(sent_commands_.rbegin(), sent_commands_.rend(), ack.id,
                                            &Command::id);
        if (sent == sent_commands_.rend()) {
            return std::nullopt;
        }
        if (sent->kind == CommandKind::SetController) {
            controller_ = sent->controller;
        } else if (sent->kind == CommandKind::SetTarget) {
            target_meters_ = sent->target_cart_position_meters;
            return target_meters_;
        } else if (sent->kind == CommandKind::SwingUp || sent->kind == CommandKind::HoldUpright) {
            // The device starts every run with target 0.
            target_meters_ = 0.0;
            return target_meters_;
        }
        return std::nullopt;
    }

    void forget() {
        sent_commands_.clear();
        controller_.reset();
        target_meters_ = 0.0;
    }

    [[nodiscard]] std::optional<ControllerKind> controller() const { return controller_; }
    [[nodiscard]] double target_meters() const { return target_meters_; }

  private:
    std::vector<Command> sent_commands_;
    std::optional<ControllerKind> controller_;
    double target_meters_{0.0};
};

std::string find_fault_name(const std::vector<SessionEvent>& events, std::size_t mode_index,
                            double run_start_seconds) {
    const double mode_seconds = events[mode_index].time_seconds;
    for (std::size_t index = mode_index; index-- > 0;) {
        const auto* fault = std::get_if<FaultLine>(&events[index].payload);
        if (events[index].time_seconds < run_start_seconds) {
            break;
        }
        if (fault != nullptr && fault->name != kLinkClosedFaultName) {
            return fault->name;
        }
    }
    for (std::size_t index = mode_index + 1; index < events.size(); ++index) {
        if (events[index].time_seconds - mode_seconds > kFaultNameWindowSeconds) {
            break;
        }
        const auto* fault = std::get_if<FaultLine>(&events[index].payload);
        if (fault != nullptr && fault->name != kLinkClosedFaultName) {
            return fault->name;
        }
    }
    return kUnknownFaultName;
}

std::vector<RunSpan> find_runs(const std::vector<SessionEvent>& events, double session_end_seconds) {
    std::vector<RunSpan> runs;
    std::optional<RunSpan> active;
    DeviceMemory device;

    const auto finish_run = [&](double end_seconds, RunEnd end, std::string fault_name) {
        active->end_seconds = end_seconds;
        active->end = end;
        active->fault_name = std::move(fault_name);
        active->segments.back().end_seconds = end_seconds;
        runs.push_back(std::move(*active));
        active.reset();
    };

    for (std::size_t index = 0; index < events.size(); ++index) {
        const SessionEvent& event = events[index];
        const double time_seconds = event.time_seconds;
        if (const auto* command = std::get_if<Command>(&event.payload)) {
            device.note_command(*command);
            if (active && command->kind == CommandKind::EmergencyStop) {
                finish_run(time_seconds, RunEnd::EmergencyStop, {});
            }
        } else if (const auto* ack = std::get_if<Ack>(&event.payload)) {
            const std::optional<double> new_target = device.note_ack(*ack);
            if (active && new_target) {
                active->target_changes.emplace_back(time_seconds, *new_target);
            }
        } else if (const auto* mode_line = std::get_if<ModeLine>(&event.payload)) {
            if (is_run_mode(mode_line->mode)) {
                if (!active) {
                    active.emplace();
                    active->start_seconds = time_seconds;
                    active->controller = device.controller();
                    active->target_changes.emplace_back(time_seconds, device.target_meters());
                    active->segments.push_back({mode_line->mode, time_seconds, time_seconds});
                } else if (active->segments.back().mode != mode_line->mode) {
                    active->segments.back().end_seconds = time_seconds;
                    active->segments.push_back({mode_line->mode, time_seconds, time_seconds});
                }
            } else if (active) {
                if (mode_line->mode == PendulumMode::Fault) {
                    finish_run(time_seconds, RunEnd::Fault,
                               find_fault_name(events, index, active->start_seconds));
                } else {
                    finish_run(time_seconds,
                               mode_line->mode == PendulumMode::EmergencyStop
                                   ? RunEnd::EmergencyStop
                                   : RunEnd::OperatorIdle,
                               {});
                }
            }
        } else if (const auto* fault = std::get_if<FaultLine>(&event.payload)) {
            const bool is_link_closed = fault->name == kLinkClosedFaultName;
            if (active) {
                finish_run(time_seconds, is_link_closed ? RunEnd::LinkClosed : RunEnd::Fault,
                           is_link_closed ? std::string{} : fault->name);
            }
            if (is_link_closed) {
                device.forget();
            }
        }
    }
    if (active) {
        finish_run(std::max(session_end_seconds, active->start_seconds), RunEnd::StillRunning, {});
    }
    return runs;
}

std::span<const Telemetry> samples_between(const std::vector<Telemetry>& samples,
                                           double begin_seconds, double end_seconds) {
    const auto first = std::ranges::lower_bound(samples, begin_seconds, {}, &Telemetry::time_seconds);
    const auto last = std::ranges::upper_bound(samples, end_seconds, {}, &Telemetry::time_seconds);
    if (first >= last) {
        return {};
    }
    return std::span<const Telemetry>{&*first, static_cast<std::size_t>(last - first)};
}

// The target in force at a time: the last change at or before it.
double target_at(const RunSpan& span, double time_seconds) {
    double target_meters = span.target_changes.empty() ? 0.0 : span.target_changes.front().second;
    for (const auto& [change_seconds, changed_target_meters] : span.target_changes) {
        if (change_seconds <= time_seconds) {
            target_meters = changed_target_meters;
        }
    }
    return target_meters;
}

// Start time of the first stretch where the condition holds for hold_seconds without a break.
template <typename Condition>
std::optional<double> first_hold_start(std::span<const Telemetry> samples, double hold_seconds,
                                       Condition is_holding) {
    std::optional<double> streak_start_seconds;
    std::optional<double> previous_seconds;
    for (const Telemetry& sample : samples) {
        // A gap in the data cannot vouch for what happened inside it.
        if (previous_seconds && sample.time_seconds - *previous_seconds > kMaximumHoldGapSeconds) {
            streak_start_seconds.reset();
        }
        previous_seconds = sample.time_seconds;
        if (!is_holding(sample)) {
            streak_start_seconds.reset();
            continue;
        }
        if (!streak_start_seconds) {
            streak_start_seconds = sample.time_seconds;
        }
        if (sample.time_seconds - *streak_start_seconds >= hold_seconds) {
            return streak_start_seconds;
        }
    }
    return std::nullopt;
}

RunMetrics measure_run(const RunSpan& span, const SessionData& session) {
    RunMetrics metrics;
    metrics.controller = span.controller;
    metrics.start_time_seconds = span.start_seconds;
    metrics.duration_seconds = span.end_seconds - span.start_seconds;
    metrics.end = span.end;
    metrics.fault_name = span.fault_name;

    const std::span<const Telemetry> run_samples =
        samples_between(session.samples, span.start_seconds, span.end_seconds);
    metrics.sample_count = run_samples.size();
    for (const Telemetry& sample : run_samples) {
        metrics.max_cart_position_meters =
            std::max(metrics.max_cart_position_meters, std::abs(sample.cart_position_meters));
        metrics.max_cart_velocity_meters_per_second =
            std::max(metrics.max_cart_velocity_meters_per_second,
                     std::abs(sample.cart_velocity_meters_per_second));
    }

    const auto swing_up = std::ranges::find(span.segments, PendulumMode::SwingUp, &ModeSegment::mode);
    if (swing_up != span.segments.end()) {
        const std::optional<double> caught_seconds = first_hold_start(
            samples_between(session.samples, swing_up->begin_seconds, span.end_seconds),
            kCatchHoldSeconds,
            [](const Telemetry& sample) {
                return std::abs(sample.rod_angle_radians) <= kCatchBandRadians;
            });
        if (caught_seconds) {
            metrics.swing_up_seconds = *caught_seconds - swing_up->begin_seconds;
        }
    }

    double angle_square_sum{0.0};
    std::size_t stabilize_sample_count{0};
    bool is_first_stabilize_segment{true};
    double first_stabilize_begin_seconds{0.0};
    for (const ModeSegment& segment : span.segments) {
        if (segment.mode != PendulumMode::Stabilize) {
            continue;
        }
        const std::span<const Telemetry> segment_samples =
            samples_between(session.samples, segment.begin_seconds, segment.end_seconds);
        if (is_first_stabilize_segment) {
            first_stabilize_begin_seconds = segment.begin_seconds;
            is_first_stabilize_segment = false;
        }
        if (!metrics.settle_seconds) {
            const std::optional<double> settled_seconds = first_hold_start(
                segment_samples, kSettleHoldSeconds, [&span](const Telemetry& sample) {
                    return std::abs(sample.rod_angle_radians) < kSettleAngleRadians &&
                           std::abs(sample.cart_position_meters -
                                    target_at(span, sample.time_seconds)) <
                               kSettlePositionToleranceMeters;
                });
            if (settled_seconds) {
                metrics.settle_seconds = *settled_seconds - first_stabilize_begin_seconds;
            }
        }
        for (const Telemetry& sample : segment_samples) {
            angle_square_sum += sample.rod_angle_radians * sample.rod_angle_radians;
            ++stabilize_sample_count;
        }
    }
    if (stabilize_sample_count > 0) {
        metrics.stabilized_rod_angle_rms_radians =
            std::sqrt(angle_square_sum / static_cast<double>(stabilize_sample_count));
    }
    return metrics;
}

MetricSummary summarize_metric(const std::vector<double>& values) {
    MetricSummary summary;
    summary.count = values.size();
    if (values.empty()) {
        return summary;
    }
    double sum{0.0};
    summary.best = values.front();
    for (const double value : values) {
        sum += value;
        summary.best = std::min(summary.best, value);
    }
    summary.mean = sum / static_cast<double>(values.size());
    return summary;
}

std::string format_cell(double value) {
    std::array<char, kNumberBufferSize> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "%.4f", value);
    return buffer.data();
}

std::string format_optional_cell(const std::optional<double>& value) {
    return value ? format_cell(*value) : std::string{};
}
} // namespace

std::vector<RunMetrics> compute_run_metrics(const SessionData& session) {
    double session_end_seconds{0.0};
    if (!session.samples.empty()) {
        session_end_seconds = session.samples.back().time_seconds;
    }
    if (!session.events.empty()) {
        session_end_seconds = std::max(session_end_seconds, session.events.back().time_seconds);
    }
    std::vector<RunMetrics> metrics;
    for (const RunSpan& span : find_runs(session.events, session_end_seconds)) {
        metrics.push_back(measure_run(span, session));
    }
    return metrics;
}

std::vector<ControllerSummary> summarize_by_controller(const std::vector<RunMetrics>& runs) {
    const std::array<std::optional<ControllerKind>, 4> kGroups{
        ControllerKind::Lqr, ControllerKind::Rl, ControllerKind::Manual, std::nullopt};
    std::vector<ControllerSummary> summaries;
    for (const std::optional<ControllerKind>& group : kGroups) {
        std::vector<double> swing_up;
        std::vector<double> settle;
        std::vector<double> rms;
        std::vector<double> max_position;
        std::vector<double> max_velocity;
        ControllerSummary summary;
        summary.controller = group;
        for (const RunMetrics& run : runs) {
            if (run.controller != group) {
                continue;
            }
            ++summary.run_count;
            if (run.settle_seconds) {
                ++summary.caught_count;
                settle.push_back(*run.settle_seconds);
            }
            if (run.swing_up_seconds) {
                swing_up.push_back(*run.swing_up_seconds);
            }
            if (run.stabilized_rod_angle_rms_radians) {
                rms.push_back(*run.stabilized_rod_angle_rms_radians);
            }
            max_position.push_back(run.max_cart_position_meters);
            max_velocity.push_back(run.max_cart_velocity_meters_per_second);
        }
        if (summary.run_count == 0) {
            continue;
        }
        summary.swing_up_seconds = summarize_metric(swing_up);
        summary.settle_seconds = summarize_metric(settle);
        summary.stabilized_rod_angle_rms_radians = summarize_metric(rms);
        summary.max_cart_position_meters = summarize_metric(max_position);
        summary.max_cart_velocity_meters_per_second = summarize_metric(max_velocity);
        summaries.push_back(summary);
    }
    return summaries;
}

std::string_view run_end_name(RunEnd end) {
    switch (end) {
    case RunEnd::StillRunning:
        return "still_running";
    case RunEnd::OperatorIdle:
        return "operator_idle";
    case RunEnd::EmergencyStop:
        return "e_stop";
    case RunEnd::Fault:
        return "fault";
    case RunEnd::LinkClosed:
        return "link_closed";
    }
    return "still_running";
}

std::string_view controller_name_or_unknown(std::optional<ControllerKind> controller) {
    return controller ? wire_name(*controller) : std::string_view{"unknown"};
}

std::string run_metrics_to_csv(const std::vector<RunMetrics>& runs, std::string_view source) {
    std::string csv =
        "run,controller,start_seconds,duration_seconds,swing_up_seconds,settle_seconds,"
        "stabilized_rod_angle_rms_rad,max_cart_position_m,max_cart_velocity_mps,end,fault";
    std::string source_cell{source};
    std::ranges::replace(source_cell, ',', ' ');
    csv += source.empty() ? "\n" : ",source\n";
    int run_number{0};
    for (const RunMetrics& run : runs) {
        ++run_number;
        std::string fault_cell = run.fault_name;
        std::ranges::replace(fault_cell, ',', ' ');
        csv += std::to_string(run_number) + ',' + std::string{controller_name_or_unknown(run.controller)} +
               ',' + format_cell(run.start_time_seconds) + ',' + format_cell(run.duration_seconds) +
               ',' + format_optional_cell(run.swing_up_seconds) + ',' +
               format_optional_cell(run.settle_seconds) + ',' +
               format_optional_cell(run.stabilized_rod_angle_rms_radians) + ',' +
               format_cell(run.max_cart_position_meters) + ',' +
               format_cell(run.max_cart_velocity_meters_per_second) + ',' +
               std::string{run_end_name(run.end)} + ',' + fault_cell +
               (source.empty() ? std::string{} : ',' + source_cell) + '\n';
    }
    return csv;
}
} // namespace pendulum::gui

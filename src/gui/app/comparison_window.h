#pragma once
#include <array>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include <imgui.h>

#include "control.h"
#include "core/recordings_folder.h"
#include "core/run_metrics.h"
#include "core/session_log.h"
#include "core/session_replay.h"

namespace pendulum::gui {
// The "Comparison" window: one row per run of the live session or of the replayed file, and a
// summary per controller, so LQR and RL can be compared. The table exports as CSV.
class ComparisonWindow {
  public:
    void show(SessionLog& live_log, const SessionReplay& replay, double now_seconds,
              bool* is_open = nullptr) {
        ImGui::SetNextWindowSize(ImVec2{kWindowWidthPixels, kWindowHeightPixels},
                                 ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("Comparison", is_open)) {
            ImGui::End();
            return;
        }
        draw_source_selection(replay);
        const std::vector<RunMetrics>& runs = current_runs(live_log, replay, now_seconds);
        const std::string& source =
            source_ == Source::Replay ? replay.source() : live_log.data().source;
        ImGui::Text("Data source: %s", source.c_str());
        if (source == kSimulationSource) {
            ImGui::SameLine();
            ImGui::TextColored(kProblemColor, "(simulated, not the rig)");
        }

        if (source_ == Source::Live) {
            if (ImGui::Button("Clear live session")) {
                live_log.clear();
                live_runs_.clear();
            }
            if (live_log.is_full()) {
                ImGui::TextColored(kProblemColor, "The live session log is full; new data is not kept");
            }
        }
        ImGui::BeginDisabled(runs.empty());
        if (ImGui::Button("Export table as CSV")) {
            const std::filesystem::path file_path =
                recordings_folder() / timestamped_file_name(kComparisonFilePrefix, local_time_now());
            const std::string error = write_text_file(file_path, run_metrics_to_csv(runs, source));
            export_message_ = error.empty() ? "Saved " + file_path.string() : error;
            is_export_failed_ = !error.empty();
        }
        ImGui::EndDisabled();
        if (!export_message_.empty()) {
            ImGui::TextColored(is_export_failed_ ? kProblemColor : kQuietColor, "%s",
                               export_message_.c_str());
        }

        ImGui::SeparatorText("Runs");
        draw_runs_table(runs);
        ImGui::SeparatorText("Per controller (mean / best)");
        draw_summary_table(runs);
        ImGui::End();
    }

  private:
    enum class Source { Live, Replay };

    static constexpr float kWindowWidthPixels = 760.0F;
    static constexpr float kWindowHeightPixels = 520.0F;
    static constexpr float kRunsTableHeightPixels = 200.0F;
    static constexpr double kLiveRecomputeSeconds = 0.5;
    static constexpr ImVec4 kProblemColor{1.0F, 0.4F, 0.3F, 1.0F};
    static constexpr ImVec4 kQuietColor{0.7F, 0.7F, 0.7F, 1.0F};
    static constexpr ImGuiTableFlags kTableFlags =
        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit;

    void draw_source_selection(const SessionReplay& replay) {
        if (!replay.is_loaded() && source_ == Source::Replay) {
            source_ = Source::Live;
        }
        if (ImGui::RadioButton("Live session", source_ == Source::Live)) {
            source_ = Source::Live;
        }
        ImGui::SameLine();
        ImGui::BeginDisabled(!replay.is_loaded());
        const std::string replay_label =
            replay.is_loaded() ? "Replayed file (" + replay.file_name() + ")" : "Replayed file";
        if (ImGui::RadioButton(replay_label.c_str(), source_ == Source::Replay)) {
            source_ = Source::Replay;
        }
        ImGui::EndDisabled();
    }

    // The metrics are recomputed only when the data changed (live: at most twice a second).
    const std::vector<RunMetrics>& current_runs(const SessionLog& live_log,
                                                const SessionReplay& replay, double now_seconds) {
        if (source_ == Source::Replay) {
            if (replay_generation_ != replay.load_generation()) {
                replay_generation_ = replay.load_generation();
                replay_runs_ = compute_run_metrics(replay.data());
            }
            return replay_runs_;
        }
        const SessionData& data = live_log.data();
        const bool is_changed = data.samples.size() != live_sample_count_ ||
                                data.events.size() != live_event_count_;
        if (is_changed && now_seconds - live_computed_seconds_ >= kLiveRecomputeSeconds) {
            live_sample_count_ = data.samples.size();
            live_event_count_ = data.events.size();
            live_computed_seconds_ = now_seconds;
            live_runs_ = compute_run_metrics(data);
        }
        return live_runs_;
    }

    static void draw_runs_table(const std::vector<RunMetrics>& runs) {
        constexpr int kColumnCount = 10;
        if (!ImGui::BeginTable("runs", kColumnCount, kTableFlags | ImGuiTableFlags_ScrollY,
                               ImVec2{0.0F, kRunsTableHeightPixels})) {
            return;
        }
        ImGui::TableSetupScrollFreeze(0, 1);
        for (const char* title : {"#", "Controller", "Start (s)", "Duration (s)", "Swing-up (s)",
                                  "Settle (s)", "RMS angle (rad)", "Max |x| (m)", "Max |v| (m/s)",
                                  "Ended"}) {
            ImGui::TableSetupColumn(title);
        }
        ImGui::TableHeadersRow();
        int run_number{0};
        for (const RunMetrics& run : runs) {
            ++run_number;
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::Text("%d", run_number);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(controller_text(run.controller).c_str());
            ImGui::TableNextColumn();
            ImGui::Text("%.1f", run.start_time_seconds);
            ImGui::TableNextColumn();
            ImGui::Text("%.1f", run.duration_seconds);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(optional_text(run.swing_up_seconds, "%.2f").c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(optional_text(run.settle_seconds, "%.2f").c_str());
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(
                optional_text(run.stabilized_rod_angle_rms_radians, "%.4f").c_str());
            ImGui::TableNextColumn();
            ImGui::Text("%.3f", run.max_cart_position_meters);
            ImGui::TableNextColumn();
            ImGui::Text("%.3f", run.max_cart_velocity_meters_per_second);
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(end_text(run).c_str());
        }
        ImGui::EndTable();
    }

    static void draw_summary_table(const std::vector<RunMetrics>& runs) {
        constexpr int kColumnCount = 8;
        if (!ImGui::BeginTable("summary", kColumnCount, kTableFlags)) {
            return;
        }
        for (const char* title : {"Controller", "Runs", "Caught", "Swing-up (s)", "Settle (s)",
                                  "RMS angle (rad)", "Max |x| (m)", "Max |v| (m/s)"}) {
            ImGui::TableSetupColumn(title);
        }
        ImGui::TableHeadersRow();
        for (const ControllerSummary& summary : summarize_by_controller(runs)) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(controller_text(summary.controller).c_str());
            ImGui::TableNextColumn();
            ImGui::Text("%zu", summary.run_count);
            ImGui::TableNextColumn();
            ImGui::Text("%zu", summary.caught_count);
            for (const MetricSummary* metric :
                 {&summary.swing_up_seconds, &summary.settle_seconds,
                  &summary.stabilized_rod_angle_rms_radians, &summary.max_cart_position_meters,
                  &summary.max_cart_velocity_meters_per_second}) {
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(metric_text(*metric).c_str());
            }
        }
        ImGui::EndTable();
    }

    [[nodiscard]] static std::string controller_text(std::optional<ControllerKind> controller) {
        return controller ? std::string{controller_label(*controller)} : "Unknown";
    }

    [[nodiscard]] static std::string format_value(const char* format, double value) {
        constexpr std::size_t kBufferSize = 32;
        std::array<char, kBufferSize> buffer{};
        std::snprintf(buffer.data(), buffer.size(), format, value);
        return buffer.data();
    }

    [[nodiscard]] static std::string optional_text(const std::optional<double>& value,
                                                   const char* format) {
        return value ? format_value(format, *value) : "-";
    }

    [[nodiscard]] static std::string metric_text(const MetricSummary& metric) {
        if (metric.count == 0) {
            return "-";
        }
        return format_value("%.3f", metric.mean) + " / " + format_value("%.3f", metric.best);
    }

    [[nodiscard]] static std::string end_text(const RunMetrics& run) {
        switch (run.end) {
        case RunEnd::StillRunning:
            return "Running";
        case RunEnd::OperatorIdle:
            return "Operator idle";
        case RunEnd::EmergencyStop:
            return "E-stop";
        case RunEnd::Fault:
            return "Fault: " + run.fault_name;
        case RunEnd::LinkClosed:
            return "Link closed";
        }
        return "Unknown";
    }

    Source source_{Source::Live};
    std::vector<RunMetrics> live_runs_;
    std::vector<RunMetrics> replay_runs_;
    std::size_t live_sample_count_{0};
    std::size_t live_event_count_{0};
    double live_computed_seconds_{0.0};
    unsigned replay_generation_{0};
    std::string export_message_;
    bool is_export_failed_{false};
};
} // namespace pendulum::gui

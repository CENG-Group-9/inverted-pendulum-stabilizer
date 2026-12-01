#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <imgui.h>
#include <implot.h>

#include "core/plot_export.h"
#include "core/protocol.h"
#include "core/recordings_folder.h"
#include "core/ring_buffer.h"

namespace pendulum::gui {
class PlotsWindow {
  public:
    // Shows the latest few seconds of the history, scrolling with the current time; while
    // paused it shows the frozen copy taken at the moment of the pause.
    void show(const RingBuffer<Telemetry>& history, double now_seconds,
              std::optional<std::string_view> data_warning, bool* is_open = nullptr) {
        if (!ImGui::Begin("Plots", is_open)) {
            ImGui::End();
            return;
        }
        if (data_warning) {
            ImGui::TextColored(kWarningColor, "%s (not live device data)",
                               std::string{*data_warning}.c_str());
        }
        draw_view_controls(history, now_seconds);

        ImGui::Checkbox("Cart position", &is_cart_position_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Cart velocity", &is_cart_velocity_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Rod angle", &is_rod_angle_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Rod angular velocity", &is_rod_angular_velocity_active_);

        // Data keeps being collected while paused; only the view is frozen.
        const std::vector<Telemetry> live_samples =
            is_paused_ ? std::vector<Telemetry>{} : history.to_vector();
        const std::vector<Telemetry>& samples = is_paused_ ? frozen_samples_ : live_samples;
        const double view_end_seconds = is_paused_ ? frozen_end_seconds_ : now_seconds;
        const int active_count = static_cast<int>(is_cart_position_active_) +
                                 static_cast<int>(is_cart_velocity_active_) +
                                 static_cast<int>(is_rod_angle_active_) +
                                 static_cast<int>(is_rod_angular_velocity_active_);
        const float plot_height_pixels =
            active_count == 0
                ? 0.0F
                : std::max(kMinimumPlotHeightPixels,
                           ImGui::GetContentRegionAvail().y / static_cast<float>(active_count) -
                               kPlotSpacingPixels);

        if (is_cart_position_active_) {
            show_plot("Cart position", "Cart position (m)", samples,
                      &Telemetry::cart_position_meters, view_end_seconds, plot_height_pixels,
                      true);
        }
        if (is_cart_velocity_active_) {
            show_plot("Cart velocity", "Cart velocity (m/s)", samples,
                      &Telemetry::cart_velocity_meters_per_second, view_end_seconds,
                      plot_height_pixels, false);
        }
        if (is_rod_angle_active_) {
            show_plot("Rod angle", "Rod angle (rad)", samples, &Telemetry::rod_angle_radians,
                      view_end_seconds, plot_height_pixels, false);
        }
        if (is_rod_angular_velocity_active_) {
            show_plot("Rod angular velocity", "Rod angular velocity (rad/s)", samples,
                      &Telemetry::rod_angular_velocity_radians_per_second, view_end_seconds,
                      plot_height_pixels, false);
        }
        ImGui::End();
    }

  private:
    static constexpr std::array<double, 3> kWindowChoicesSeconds{5.0, 10.0, 20.0};
    static constexpr float kMinimumPlotHeightPixels = 110.0F;
    static constexpr float kPlotSpacingPixels = 6.0F;
    // The cart position plot starts this far either side of the centre, so both limits show.
    static constexpr double kCartPlotHalfRangeMeters = 0.46;
    static constexpr float kRailLineWeightPixels = 1.5F;
    static constexpr ImVec4 kWarningColor{1.0F, 0.75F, 0.1F, 1.0F};
    static constexpr ImVec4 kSoftLimitColor{1.0F, 0.75F, 0.1F, 1.0F};
    static constexpr ImVec4 kRailEndColor{1.0F, 0.25F, 0.2F, 1.0F};
    static constexpr ImVec4 kProblemColor{1.0F, 0.4F, 0.3F, 1.0F};

    void draw_view_controls(const RingBuffer<Telemetry>& history, double now_seconds) {
        if (ImGui::Button(is_paused_ ? "Resume" : "Pause")) {
            is_paused_ = !is_paused_;
            if (is_paused_) {
                frozen_samples_ = history.to_vector();
                frozen_end_seconds_ = now_seconds;
            } else {
                frozen_samples_.clear();
            }
        }
        ImGui::SameLine();
        ImGui::TextUnformatted("Window:");
        for (const double choice_seconds : kWindowChoicesSeconds) {
            ImGui::SameLine();
            const std::string label = std::to_string(static_cast<int>(choice_seconds)) + " s";
            if (ImGui::RadioButton(label.c_str(), window_seconds_ == choice_seconds)) {
                window_seconds_ = choice_seconds;
            }
        }
        ImGui::SameLine();
        if (ImGui::Button("Save plot data")) {
            save_visible_window(history, now_seconds);
        }
        if (is_paused_) {
            ImGui::SameLine();
            ImGui::TextColored(kWarningColor, "PAUSED (data still being collected)");
        }
        if (!save_message_.empty()) {
            ImGui::TextColored(is_save_failure_ ? kProblemColor : ImVec4{0.2F, 0.85F, 0.3F, 1.0F},
                               "%s", save_message_.c_str());
        }
    }

    // Writes exactly the samples the plots show now (frozen copy while paused) to recordings/.
    void save_visible_window(const RingBuffer<Telemetry>& history, double now_seconds) {
        const std::vector<Telemetry> samples =
            is_paused_ ? frozen_samples_ : history.to_vector();
        const double view_end_seconds = is_paused_ ? frozen_end_seconds_ : now_seconds;
        const std::vector<Telemetry> visible =
            select_visible_window(samples, view_end_seconds, window_seconds_);
        if (visible.empty()) {
            save_message_ = "Nothing to save: no samples in the visible window";
            is_save_failure_ = true;
            return;
        }
        const std::filesystem::path file_path =
            recordings_folder() / timestamped_file_name(kPlotFilePrefix, local_time_now());
        const std::string error = write_text_file(file_path, plot_window_csv(visible));
        is_save_failure_ = !error.empty();
        save_message_ = error.empty() ? "Saved " + std::to_string(visible.size()) +
                                            " samples to " + file_path.string()
                                      : error;
    }

    void show_plot(const char* plot_title, const char* value_label,
                   const std::vector<Telemetry>& samples, double Telemetry::*value_member,
                   double view_end_seconds, float plot_height_pixels, bool has_rail_limits) const {
        if (!ImPlot::BeginPlot(plot_title, ImVec2(-1, plot_height_pixels))) {
            return;
        }
        ImPlot::SetupAxes("Time (s)", value_label, ImPlotAxisFlags_None,
                          has_rail_limits ? ImPlotAxisFlags_None : ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, view_end_seconds - window_seconds_, view_end_seconds,
                                ImPlotCond_Always);
        if (has_rail_limits) {
            ImPlot::SetupAxisLimits(ImAxis_Y1, -kCartPlotHalfRangeMeters, kCartPlotHalfRangeMeters,
                                    ImPlotCond_Once);
        }
        if (!samples.empty()) {
            ImPlot::PlotLine(value_label, &samples.front().time_seconds,
                             &(samples.front().*value_member), static_cast<int>(samples.size()),
                             ImPlotSpec(ImPlotProp_Stride, static_cast<int>(sizeof(Telemetry))));
        }
        if (has_rail_limits) {
            draw_rail_limit_lines();
        }
        ImPlot::EndPlot();
    }

    // Horizontal lines at the soft limit (amber) and the hard rail ends (red).
    static void draw_rail_limit_lines() {
        constexpr int kHorizontalFlag = static_cast<int>(ImPlotInfLinesFlags_Horizontal);
        const std::array<double, 2> soft_limits{-kTargetLimitMeters, kTargetLimitMeters};
        const std::array<double, 2> rail_ends{-kRailHalfTravelMeters, kRailHalfTravelMeters};
        ImPlot::PlotInfLines("Soft limit (+-0.378 m)", soft_limits.data(),
                             static_cast<int>(soft_limits.size()),
                             ImPlotSpec(ImPlotProp_Flags, kHorizontalFlag, ImPlotProp_LineColor,
                                        kSoftLimitColor, ImPlotProp_LineWeight,
                                        kRailLineWeightPixels));
        ImPlot::PlotInfLines("Rail end (+-0.42 m)", rail_ends.data(),
                             static_cast<int>(rail_ends.size()),
                             ImPlotSpec(ImPlotProp_Flags, kHorizontalFlag, ImPlotProp_LineColor,
                                        kRailEndColor, ImPlotProp_LineWeight,
                                        kRailLineWeightPixels));
    }

    bool is_cart_position_active_{true};
    bool is_cart_velocity_active_{true};
    bool is_rod_angle_active_{true};
    bool is_rod_angular_velocity_active_{true};
    bool is_paused_{false};
    double window_seconds_{10.0};
    std::vector<Telemetry> frozen_samples_;
    double frozen_end_seconds_{0.0};
    std::string save_message_;
    bool is_save_failure_{false};
};
} // namespace pendulum::gui

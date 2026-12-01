#pragma once
#include <algorithm>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <imgui.h>
#include <implot.h>

#include "core/protocol.h"
#include "core/ring_buffer.h"

namespace pendulum::gui {
class PlotsWindow {
  public:
    // Shows the latest few seconds of the history, scrolling with the current time.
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
        ImGui::Checkbox("Cart position", &is_cart_position_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Cart velocity", &is_cart_velocity_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Rod angle", &is_rod_angle_active_);
        ImGui::SameLine();
        ImGui::Checkbox("Rod angular velocity", &is_rod_angular_velocity_active_);

        const std::vector<Telemetry> samples = history.to_vector();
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
                      &Telemetry::cart_position_meters, now_seconds, plot_height_pixels);
        }
        if (is_cart_velocity_active_) {
            show_plot("Cart velocity", "Cart velocity (m/s)", samples,
                      &Telemetry::cart_velocity_meters_per_second, now_seconds,
                      plot_height_pixels);
        }
        if (is_rod_angle_active_) {
            show_plot("Rod angle", "Rod angle (rad)", samples, &Telemetry::rod_angle_radians,
                      now_seconds, plot_height_pixels);
        }
        if (is_rod_angular_velocity_active_) {
            show_plot("Rod angular velocity", "Rod angular velocity (rad/s)", samples,
                      &Telemetry::rod_angular_velocity_radians_per_second, now_seconds,
                      plot_height_pixels);
        }
        ImGui::End();
    }

  private:
    static constexpr double kWindowDurationSeconds = 10.0;
    static constexpr float kMinimumPlotHeightPixels = 110.0F;
    static constexpr float kPlotSpacingPixels = 6.0F;
    static constexpr ImVec4 kWarningColor{1.0F, 0.75F, 0.1F, 1.0F};

    static void show_plot(const char* plot_title, const char* value_label,
                          const std::vector<Telemetry>& samples, double Telemetry::*value_member,
                          double now_seconds, float plot_height_pixels) {
        if (!ImPlot::BeginPlot(plot_title, ImVec2(-1, plot_height_pixels))) {
            return;
        }
        ImPlot::SetupAxes("Time (s)", value_label, ImPlotAxisFlags_None, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisLimits(ImAxis_X1, now_seconds - kWindowDurationSeconds, now_seconds,
                                ImPlotCond_Always);
        if (!samples.empty()) {
            ImPlot::PlotLine(value_label, &samples.front().time_seconds,
                             &(samples.front().*value_member), static_cast<int>(samples.size()),
                             ImPlotSpec(ImPlotProp_Stride, static_cast<int>(sizeof(Telemetry))));
        }
        ImPlot::EndPlot();
    }

    bool is_cart_position_active_{true};
    bool is_cart_velocity_active_{true};
    bool is_rod_angle_active_{true};
    bool is_rod_angular_velocity_active_{true};
};
} // namespace pendulum::gui

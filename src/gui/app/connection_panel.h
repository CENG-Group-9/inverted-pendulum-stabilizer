#pragma once
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include <imgui.h>

#include "core/pendulum_link.h"
#include "core/telemetry_rate.h"
#include "libserialport_port.h"
#include "telemetry_view.h"

namespace pendulum::gui {
[[nodiscard]] inline std::string_view link_state_label(LinkState state) {
    switch (state) {
    case LinkState::Disconnected:
        return "Disconnected";
    case LinkState::Open:
        return "Open (no telemetry yet)";
    case LinkState::Receiving:
        return "Receiving";
    case LinkState::Stale:
        return "Stale (telemetry stopped)";
    }
    return "Unknown";
}

[[nodiscard]] inline ImVec4 link_state_color(LinkState state) {
    switch (state) {
    case LinkState::Disconnected:
        return ImVec4{0.6F, 0.6F, 0.6F, 1.0F};
    case LinkState::Open:
        return ImVec4{1.0F, 0.85F, 0.2F, 1.0F};
    case LinkState::Receiving:
        return ImVec4{0.2F, 0.85F, 0.3F, 1.0F};
    case LinkState::Stale:
        return ImVec4{1.0F, 0.4F, 0.2F, 1.0F};
    }
    return ImVec4{1.0F, 1.0F, 1.0F, 1.0F};
}

// Port selection, connect/disconnect, link state, telemetry rate, last fault and the demo toggle.
class ConnectionPanel {
  public:
    ConnectionPanel() { refresh_ports(); }

    void draw(PendulumLink& link, TelemetryView& telemetry_view, double now_seconds) {
        const bool is_connected = link.is_connected();

        ImGui::BeginDisabled(is_connected);
        draw_port_selector();
        ImGui::EndDisabled();

        if (is_connected) {
            if (ImGui::Button("Disconnect")) {
                link.disconnect();
            }
        } else {
            ImGui::BeginDisabled(selected_port_index_ >= port_names_.size());
            if (ImGui::Button("Connect")) {
                const bool is_opened = link.connect(port_names_[selected_port_index_]);
                connect_error_ = is_opened ? std::string{}
                                           : "Could not open " + port_names_[selected_port_index_];
            }
            ImGui::EndDisabled();
        }
        if (!connect_error_.empty() && !link.is_connected()) {
            ImGui::TextColored(ImVec4{1.0F, 0.4F, 0.3F, 1.0F}, "%s", connect_error_.c_str());
        }

        ImGui::Text("State:");
        ImGui::SameLine();
        ImGui::TextColored(link_state_color(link.state()), "%s",
                           std::string{link_state_label(link.state())}.c_str());
        ImGui::Text("Telemetry rate: %.0f samples/s",
                    telemetry_rate_hertz(link.telemetry_history(), now_seconds, kRateWindowSeconds));
        if (link.last_fault()) {
            ImGui::TextColored(ImVec4{1.0F, 0.4F, 0.3F, 1.0F}, "Last fault: %s",
                               link.last_fault()->c_str());
        } else {
            ImGui::TextDisabled("Last fault: none");
        }

        bool is_demo_enabled = telemetry_view.is_demo_enabled();
        if (ImGui::Checkbox("Show demo data", &is_demo_enabled)) {
            telemetry_view.set_demo_enabled(is_demo_enabled);
        }
        if (is_demo_enabled) {
            ImGui::TextColored(ImVec4{1.0F, 0.75F, 0.1F, 1.0F},
                               "DEMO DATA: plots and 3D twin are not from the device");
        }
    }

  private:
    static constexpr double kRateWindowSeconds = 1.0;

    void refresh_ports() {
        const std::string previous_selection =
            selected_port_index_ < port_names_.size() ? port_names_[selected_port_index_]
                                                      : std::string{};
        port_names_ = list_serial_port_names();
        selected_port_index_ = 0;
        for (std::size_t index = 0; index < port_names_.size(); ++index) {
            if (port_names_[index] == previous_selection) {
                selected_port_index_ = index;
            }
        }
    }

    void draw_port_selector() {
        const char* preview_label = selected_port_index_ < port_names_.size()
                                        ? port_names_[selected_port_index_].c_str()
                                        : "(no ports found)";
        if (ImGui::BeginCombo("Port", preview_label)) {
            for (std::size_t index = 0; index < port_names_.size(); ++index) {
                const bool is_selected = index == selected_port_index_;
                if (ImGui::Selectable(port_names_[index].c_str(), is_selected)) {
                    selected_port_index_ = index;
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            refresh_ports();
        }
    }

    std::vector<std::string> port_names_;
    std::size_t selected_port_index_{0};
    std::string connect_error_;
};
} // namespace pendulum::gui

#pragma once
#include <array>
#include <cstddef>
#include <cstdio>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <imgui.h>

#include "core/cart_control.h"
#include "core/gui_settings.h"
#include "core/pendulum_link.h"
#include "core/reconnect_policy.h"
#include "core/simulated_serial_port.h"
#include "core/session_recorder.h"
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

// "m:ss" for a recording time.
[[nodiscard]] inline std::string format_elapsed(double elapsed_seconds) {
    const int total_seconds = static_cast<int>(elapsed_seconds);
    constexpr int kSecondsPerMinute = 60;
    constexpr std::size_t kBufferSize = 24;
    std::array<char, kBufferSize> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "%d:%02d", total_seconds / kSecondsPerMinute,
                  total_seconds % kSecondsPerMinute);
    return buffer.data();
}

// Port selection (the built-in simulator is listed first), connect/disconnect, link state,
// telemetry rate and last fault. Remembers the last port and controller in a small settings
// file, and reopens a real port that dropped by itself; neither ever sends a command.
class ConnectionPanel {
  public:
    ConnectionPanel() : settings_{load_gui_settings(kGuiSettingsFileName)} { refresh_ports(); }

    [[nodiscard]] const GuiSettings& settings() const { return settings_; }

    // Selects the simulator after it was connected without the Connect button; saves nothing.
    void adopt_simulation_connection() {
        for (std::size_t index = 0; index < port_names_.size(); ++index) {
            if (port_names_[index] == kSimulationPortName) {
                selected_port_index_ = index;
            }
        }
        reconnect_policy_.note_user_connected(kSimulationPortName);
    }

    void remember_controller(ControllerKind controller) {
        settings_.last_controller = controller;
        save_settings();
    }

    // Once per frame before polling the link: retries a dropped real port every second.
    void update(PendulumLink& link, TelemetryView& telemetry_view, double now_seconds) {
        const std::optional<std::string> port_to_open =
            reconnect_policy_.update(link.is_connected(), now_seconds, link.is_auto_reconnect_safe());
        if (!port_to_open) {
            return;
        }
        const bool is_opened = link.connect(*port_to_open, now_seconds);
        reconnect_policy_.note_attempt_result(is_opened, now_seconds);
        if (is_opened) {
            telemetry_view.set_simulated(false);
        }
    }

    void draw(PendulumLink& link, TelemetryView& telemetry_view, const SessionRecorder& recorder,
              double now_seconds, CartController& cart_controller) {
        const bool is_connected = link.is_connected();
        const bool is_reconnecting = reconnect_policy_.is_reconnecting();

        ImGui::BeginDisabled(is_connected || is_reconnecting);
        draw_port_selector();
        ImGui::EndDisabled();

        if (is_connected) {
            if (ImGui::Button("Disconnect")) {
                reconnect_policy_.note_user_disconnected();
                cart_controller.release_inputs(link); // drive 0 before the port closes
                link.disconnect();
                telemetry_view.set_simulated(false);
            }
        } else if (is_reconnecting) {
            ImGui::TextColored(kReconnectingColor, "Reconnecting to %s... (attempt %d)",
                               reconnect_policy_.port_name().c_str(),
                               reconnect_policy_.attempt_count() + 1);
            if (ImGui::Button("Cancel")) {
                reconnect_policy_.note_user_disconnected();
            }
            ImGui::TextDisabled("Nothing is resent after reconnecting: confirm the controller again");
        } else {
            ImGui::BeginDisabled(selected_port_index_ >= port_names_.size());
            if (ImGui::Button("Connect")) {
                const std::string& port_name = port_names_[selected_port_index_];
                const bool is_opened = link.connect(port_name, now_seconds);
                connect_error_ = is_opened ? std::string{} : "Could not open " + port_name;
                telemetry_view.set_simulated(is_opened && port_name == kSimulationPortName);
                if (is_opened) {
                    reconnect_policy_.note_user_connected(port_name);
                    settings_.last_port_name = port_name;
                    save_settings();
                }
            }
            ImGui::EndDisabled();
        }
        if (reconnect_policy_.is_held_back_by_safety() && !is_connected && !is_reconnecting) {
            ImGui::TextColored(kReconnectingColor,
                               "Link lost with an emergency stop not released: not reconnecting "
                               "by itself. Connect by hand, then press Idle.");
        }
        if (!connect_error_.empty() && !link.is_connected()) {
            ImGui::TextColored(ImVec4{1.0F, 0.4F, 0.3F, 1.0F}, "%s", connect_error_.c_str());
        }

        if (!save_error_.empty()) {
            ImGui::TextDisabled("Settings not saved: %s", save_error_.c_str());
        }

        if (recorder.is_recording()) {
            ImGui::TextColored(kRecordingColor, "REC %s", format_elapsed(recorder.elapsed_seconds()).c_str());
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

        if (telemetry_view.is_simulated() && link.is_connected()) {
            ImGui::PushTextWrapPos(0.0F);
            ImGui::TextColored(kSimulationColor,
                               "SIMULATION: plots and 3D twin show simulated data, not the rig");
            ImGui::PopTextWrapPos();
        }
    }

  private:
    static constexpr double kRateWindowSeconds = 1.0;
    static constexpr ImVec4 kSimulationColor{1.0F, 0.75F, 0.1F, 1.0F};
    static constexpr ImVec4 kRecordingColor{1.0F, 0.15F, 0.15F, 1.0F};
    static constexpr ImVec4 kReconnectingColor{1.0F, 0.75F, 0.1F, 1.0F};

    void save_settings() {
        save_error_ = save_gui_settings(kGuiSettingsFileName, settings_);
    }

    // The first call (empty list) falls back to the port remembered from the last run.
    void refresh_ports() {
        const std::string previous_selection =
            selected_port_index_ < port_names_.size() ? port_names_[selected_port_index_]
                                                      : settings_.last_port_name;
        port_names_ = {kSimulationPortName};
        for (std::string& name : list_serial_port_names()) {
            port_names_.push_back(std::move(name));
        }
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
        if (selected_port_index_ < port_names_.size() &&
            port_names_[selected_port_index_] == kSimulationPortName) {
            ImGui::TextColored(kSimulationColor, "Built-in simulator: no hardware, simulated data");
        }
    }

    GuiSettings settings_;
    ReconnectPolicy reconnect_policy_;
    std::vector<std::string> port_names_;
    std::size_t selected_port_index_{0};
    std::string connect_error_;
    std::string save_error_;
};
} // namespace pendulum::gui

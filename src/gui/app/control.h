#pragma once
#include <imgui.h>

#include "system_status.h"

namespace pendulum::gui {
class ControlWindow {
  public:
    static void show_control_window(StatusController& status_controller, bool* p_open = NULL) {
        static bool is_mode_changed = false;
        static ImGuiDockNodeFlags flags;

        ImGui::DockSpaceOverViewport(0, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);

        // Refocus our window to minimize perceived loss of focus when changing mode (caused by the
        // fact that each use a different window, which would not happen in a real app)
        if (is_mode_changed)
            ImGui::SetNextWindowFocus();

        ImGui::Begin("Examples: Dockspace", p_open, ImGuiWindowFlags_MenuBar);

        ImGui::SeparatorText("Inverted pendulum controllers");
        is_mode_changed = false;
        int selected_mode = static_cast<int>(status_controller.controller_mode());
        if (ImGui::RadioButton("RL controller", &selected_mode, 0)) {
            status_controller.set_controller_mode(ControllerMode::Rl);
            is_mode_changed = true;
        }
        if (ImGui::RadioButton("LQR controller", &selected_mode, 1)) {
            status_controller.set_controller_mode(ControllerMode::Lqr);
            is_mode_changed = true;
        }
        if (ImGui::RadioButton("Manual controller", &selected_mode, 2)) {
            status_controller.set_controller_mode(ControllerMode::Manual);
            is_mode_changed = true;
        }

        ImGui::SeparatorText("Session control");
        const bool is_device_connected = status_controller.is_telemetry_connected();
        ImGui::BeginDisabled(!is_device_connected);
        if (ImGui::Button("Start")) {
            status_controller.send_start_command();
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            status_controller.send_reset_command();
        }
        ImGui::EndDisabled();
        if (!is_device_connected) {
            ImGui::TextDisabled("Connect a device to send commands.");
        }

        ImGui::End();
    }
};
} // namespace pendulum::gui

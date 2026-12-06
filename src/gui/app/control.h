#pragma once
#include <imgui.h>

#include "system_status.h"

namespace pendulum::gui {
class ControlWindow {
  public:
    static void show_control_window(StatusController& status_controller, bool* p_open = NULL) {
        ImGui::DockSpaceOverViewport(0, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);

        ImGui::Begin("Examples: Dockspace", p_open, ImGuiWindowFlags_MenuBar);

        const CommandSession& session = status_controller.command_session();
        const std::optional<SystemStatus>& telemetry = status_controller.live_telemetry();

        show_device_status(telemetry);

        ImGui::SeparatorText("Inverted pendulum controllers");
        // The selection shows the device's controller; clicking asks the device to switch.
        const char* controller_block = session.controller_blocked_reason();
        int selected_mode = telemetry ? static_cast<int>(telemetry->controller_mode) : -1;
        ImGui::BeginDisabled(controller_block != nullptr);
        if (ImGui::RadioButton("RL controller", &selected_mode, 0)) {
            status_controller.request_controller(ControllerMode::Rl);
        }
        if (ImGui::RadioButton("LQR controller", &selected_mode, 1)) {
            status_controller.request_controller(ControllerMode::Lqr);
        }
        ImGui::EndDisabled();
        // Always one line, so the buttons below never move.
        ImGui::TextDisabled("%s", controller_block != nullptr ? controller_block : "");

        ImGui::SeparatorText("Session control");
        const char* start_block = session.start_blocked_reason();
        ImGui::BeginDisabled(start_block != nullptr);
        if (ImGui::Button("Start")) {
            status_controller.request_start();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!status_controller.is_telemetry_connected());
        if (ImGui::Button("Reset")) {
            status_controller.request_reset();
        }
        ImGui::EndDisabled();
        if (!status_controller.is_telemetry_connected()) {
            ImGui::TextDisabled("Connect a device to send commands.");
        } else if (start_block != nullptr) {
            ImGui::TextDisabled("Start: %s", start_block);
        }

        show_command_feedback(session);

        ImGui::End();
    }

  private:
    static void show_device_status(const std::optional<SystemStatus>& telemetry) {
        ImGui::SeparatorText("Device");
        if (!telemetry) {
            // Same line count as below, so the buttons never move.
            ImGui::TextDisabled("State: unknown (no telemetry)");
            ImGui::TextDisabled("Controller: -");
            ImGui::TextDisabled("Target: -");
            return;
        }
        const bool is_fault = telemetry->device_state == DeviceState::Fault;
        if (is_fault) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9F, 0.25F, 0.2F, 1.0F));
        }
        ImGui::Text("State: %s", device_state_name(telemetry->device_state));
        if (is_fault) {
            ImGui::PopStyleColor();
        }
        ImGui::Text("Controller: %s", controller_mode_name(telemetry->controller_mode));
        ImGui::Text("Target: %+.3f m", telemetry->target_position_meters);
    }

    static void show_command_feedback(const CommandSession& session) {
        const std::optional<CommandFeedback>& feedback = session.feedback();
        if (!feedback) {
            return;
        }
        const char* result_text = "";
        ImVec4 color{0.7F, 0.7F, 0.7F, 1.0F};
        switch (feedback->result) {
        case CommandResult::Sent:
            result_text = session.is_reset_pending() ? "sent, waiting for idle" : "sent";
            break;
        case CommandResult::Done:
            result_text = "done";
            color = ImVec4(0.2F, 0.8F, 0.2F, 1.0F);
            break;
        case CommandResult::NoConfirmation:
            result_text = "no confirmation";
            color = ImVec4(0.9F, 0.7F, 0.2F, 1.0F);
            break;
        case CommandResult::Failed:
            result_text = "failed: the device did not return to idle";
            color = ImVec4(0.9F, 0.25F, 0.2F, 1.0F);
            break;
        }
        ImGui::PushStyleColor(ImGuiCol_Text, color);
        ImGui::Text("%s: %s", feedback->command_name.c_str(), result_text);
        ImGui::PopStyleColor();
    }
};
} // namespace pendulum::gui

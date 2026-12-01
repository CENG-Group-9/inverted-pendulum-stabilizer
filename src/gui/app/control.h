#pragma once
#include <optional>
#include <string>
#include <string_view>

#include <imgui.h>

#include "connection_panel.h"
#include "core/pendulum_link.h"
#include "core/protocol.h"
#include "telemetry_view.h"

namespace pendulum::gui {
[[nodiscard]] inline std::string_view controller_label(ControllerKind controller) {
    switch (controller) {
    case ControllerKind::Lqr:
        return "LQR";
    case ControllerKind::Rl:
        return "RL";
    case ControllerKind::Manual:
        return "Manual";
    }
    return "Unknown";
}

[[nodiscard]] inline std::string_view command_label(CommandKind kind) {
    switch (kind) {
    case CommandKind::SwingUp:
        return "Swing-up";
    case CommandKind::HoldUpright:
        return "Hold upright";
    case CommandKind::Idle:
        return "Idle";
    case CommandKind::EmergencyStop:
        return "Emergency stop";
    case CommandKind::SetTarget:
        return "Set target";
    case CommandKind::Drive:
        return "Drive";
    case CommandKind::SetController:
        return "Set controller";
    }
    return "Unknown";
}

[[nodiscard]] inline std::string_view mode_label(PendulumMode mode) {
    switch (mode) {
    case PendulumMode::Idle:
        return "Idle";
    case PendulumMode::SwingUp:
        return "Swing-up";
    case PendulumMode::Stabilize:
        return "Hold upright";
    case PendulumMode::EmergencyStop:
        return "Emergency stop";
    case PendulumMode::Fault:
        return "Fault";
    }
    return "Unknown";
}

// The "Control" window: connection, controller selection, mode buttons and command feedback.
class ControlWindow {
  public:
    // are_commands_suppressed drops this frame's button presses, e.g. when Space was an e-stop.
    void show(PendulumLink& link, TelemetryView& telemetry_view, double now_seconds,
              bool are_commands_suppressed, bool* is_open = nullptr) {
        if (!link.is_connected()) {
            requested_controller_.reset();
        }

        ImGui::Begin("Control", is_open);
        ImGui::SeparatorText("Connection");
        connection_panel_.draw(link, telemetry_view, now_seconds);

        ImGui::SeparatorText("Controller");
        draw_controller_selection(link, are_commands_suppressed);

        ImGui::SeparatorText("Mode");
        draw_mode_buttons(link, are_commands_suppressed);

        ImGui::SeparatorText("Last command");
        draw_last_command_result(link);
        ImGui::End();
    }

  private:
    void draw_controller_selection(PendulumLink& link, bool are_commands_suppressed) {
        ImGui::BeginDisabled(link.command_block_reason(CommandKind::SetController).has_value());
        for (const ControllerKind controller :
             {ControllerKind::Lqr, ControllerKind::Rl, ControllerKind::Manual}) {
            const bool is_requested = requested_controller_ == controller;
            const std::string label{controller_label(controller)};
            if (ImGui::RadioButton(label.c_str(), is_requested) && !are_commands_suppressed) {
                if (link.send_set_controller(controller)) {
                    requested_controller_ = controller;
                }
            }
        }
        ImGui::EndDisabled();
        draw_block_reason(link, CommandKind::SetController);

        ImGui::Text("Requested: %s", requested_controller_
                                         ? std::string{controller_label(*requested_controller_)}.c_str()
                                         : "none");
        const std::optional<ControllerKind>& confirmed = link.confirmed_controller();
        ImGui::Text("Confirmed by device: %s",
                    confirmed ? std::string{controller_label(*confirmed)}.c_str() : "none");
    }

    static void draw_mode_buttons(PendulumLink& link, bool are_commands_suppressed) {
        draw_mode_button(link, CommandKind::Idle, "Idle", are_commands_suppressed);
        ImGui::SameLine();
        draw_mode_button(link, CommandKind::SwingUp, "Swing-up", are_commands_suppressed);
        ImGui::SameLine();
        draw_mode_button(link, CommandKind::HoldUpright, "Hold upright", are_commands_suppressed);
        draw_block_reason(link, CommandKind::SwingUp);

        const std::optional<PendulumMode>& mode = link.mode();
        const bool is_mode_current = mode && link.state() == LinkState::Receiving;
        ImGui::Text("Device mode: %s",
                    is_mode_current ? std::string{mode_label(*mode)}.c_str() : "unknown");
    }

    static void draw_mode_button(PendulumLink& link, CommandKind kind, const char* label,
                                 bool are_commands_suppressed) {
        ImGui::BeginDisabled(link.command_block_reason(kind).has_value());
        if (ImGui::Button(label) && !are_commands_suppressed) {
            [[maybe_unused]] const std::optional<int> command_id = link.send(kind);
        }
        ImGui::EndDisabled();
    }

    // Tells why the buttons of this kind are disabled.
    static void draw_block_reason(const PendulumLink& link, CommandKind kind) {
        if (const auto reason = link.command_block_reason(kind)) {
            ImGui::TextDisabled("Disabled: %s", std::string{*reason}.c_str());
        }
    }

    static void draw_last_command_result(const PendulumLink& link) {
        const std::optional<CommandResult>& result = link.last_command_result();
        if (!result) {
            ImGui::TextDisabled("No command sent yet");
            return;
        }
        const std::string kind_text{command_label(result->kind)};
        switch (result->outcome) {
        case CommandOutcome::Accepted:
            ImGui::TextColored(ImVec4{0.2F, 0.85F, 0.3F, 1.0F}, "#%d %s: accepted", result->id,
                               kind_text.c_str());
            break;
        case CommandOutcome::Rejected:
            ImGui::TextColored(ImVec4{1.0F, 0.4F, 0.3F, 1.0F}, "#%d %s: rejected (%s)",
                               result->id, kind_text.c_str(),
                               result->reason.empty() ? "no reason given" : result->reason.c_str());
            break;
        case CommandOutcome::TimedOut:
            ImGui::TextColored(ImVec4{1.0F, 0.75F, 0.1F, 1.0F}, "#%d %s: no ack", result->id,
                               kind_text.c_str());
            break;
        }
    }

    ConnectionPanel connection_panel_;
    std::optional<ControllerKind> requested_controller_;
};
} // namespace pendulum::gui

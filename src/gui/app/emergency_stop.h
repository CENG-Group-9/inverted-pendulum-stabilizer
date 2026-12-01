#pragma once
#include <string>

#include <imgui.h>
#include <imgui_internal.h>

#include "core/pendulum_link.h"

namespace pendulum::gui {
// Always-visible emergency stop: a fixed overlay that cannot be docked, moved or closed.
class EmergencyStopOverlay {
  public:
    // Sends the stop at once, never behind a confirmation. When not connected it is latched and
    // sent on the next connection.
    // The link resends it until acked and keeps the outcome, even after the link drops.
    static void trigger(PendulumLink& link) {
        [[maybe_unused]] const auto command_id = link.emergency_stop();
    }

    // Draw last in the frame: it is also brought in front of every other window.
    static void draw(PendulumLink& link) {
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        const ImVec2 anchor{viewport->WorkPos.x + viewport->WorkSize.x * 0.5F,
                            viewport->WorkPos.y + viewport->WorkSize.y - kScreenMarginPixels};
        ImGui::SetNextWindowPos(anchor, ImGuiCond_Always, ImVec2{0.5F, 1.0F});
        constexpr ImGuiWindowFlags kOverlayFlags =
            ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoDocking |
            ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize |
            ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav;
        ImGui::Begin("##emergency_stop_overlay", nullptr, kOverlayFlags);
        ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow()); // never covered by others

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0.75F, 0.05F, 0.05F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4{0.90F, 0.10F, 0.10F, 1.0F});
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4{1.00F, 0.25F, 0.25F, 1.0F});
        if (ImGui::Button("EMERGENCY STOP", ImVec2{kButtonWidthPixels, kButtonHeightPixels})) {
            trigger(link);
        }
        ImGui::PopStyleColor(3);

        const std::string status_text = status_message(link);
        const EmergencyStopStatus status = link.emergency_stop_status();
        const bool is_failure = status == EmergencyStopStatus::Rejected ||
                                status == EmergencyStopStatus::GaveUp ||
                                status == EmergencyStopStatus::WriteFailed ||
                                status == EmergencyStopStatus::NotConnected;
        if (is_failure) {
            ImGui::TextColored(ImVec4{1.0F, 0.3F, 0.3F, 1.0F}, "%s", status_text.c_str());
        } else {
            ImGui::TextUnformatted(status_text.c_str());
        }
        ImGui::End();
    }

  private:
    static constexpr float kButtonWidthPixels = 320.0F;
    static constexpr float kButtonHeightPixels = 80.0F;
    static constexpr float kScreenMarginPixels = 16.0F;

    [[nodiscard]] static std::string status_message(const PendulumLink& link) {
        switch (link.emergency_stop_status()) {
        case EmergencyStopStatus::Sending:
            return "Stop sent, resending until the device acknowledges";
        case EmergencyStopStatus::Acknowledged:
            return "Stop acknowledged by the device";
        case EmergencyStopStatus::Rejected:
            return "Stop REJECTED by the device: " + link.emergency_stop_reason();
        case EmergencyStopStatus::GaveUp:
            return "STOP NOT CONFIRMED: no ack after all attempts";
        case EmergencyStopStatus::WriteFailed:
            return "STOP NOT SENT: the port write failed";
        case EmergencyStopStatus::NotConnected:
            return "STOP NOT SENT: not connected. It is sent when you connect again";
        case EmergencyStopStatus::None:
            break;
        }
        if (!link.is_connected()) {
            return "Not connected. Pressing the button latches a stop for the next connection";
        }
        return "Ready. Press the button or Space";
    }
};
} // namespace pendulum::gui

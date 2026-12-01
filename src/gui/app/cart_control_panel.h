#pragma once
#include <array>
#include <cstddef>
#include <cstdio>
#include <string>

#include <imgui.h>

#include "core/cart_control.h"
#include "core/pendulum_link.h"

namespace pendulum::gui {
// Target slider, Center, drive speed and the hold buttons; arrow keys do the same as the
// buttons. Space is never read here: it belongs to the emergency stop.
class CartControlPanel {
  public:
    // are_commands_suppressed drops this frame's input, e.g. when Space was an e-stop.
    void draw(PendulumLink& link, bool are_commands_suppressed, bool is_window_focused) {
        const CartControlAvailability availability = cart_control_availability(link);
        const bool is_blocked = availability.mode == CartControlMode::Blocked;
        is_button_held_left_ = false;
        is_button_held_right_ = false;

        ImGui::SeparatorText("Cart");
        ImGui::BeginDisabled(is_blocked);
        float target_meters = static_cast<float>(controller_.target_meters());
        if (ImGui::SliderFloat("Target (m)", &target_meters, -static_cast<float>(kTargetLimitMeters),
                               static_cast<float>(kTargetLimitMeters), "%.3f") &&
            !are_commands_suppressed) {
            controller_.request_target(static_cast<double>(target_meters));
        }
        if (ImGui::Button("Center") && !are_commands_suppressed) {
            controller_.request_target(0.0);
        }
        ImGui::SameLine();
        ImGui::ArrowButton("##hold_left", ImGuiDir_Left);
        is_button_held_left_ = is_window_focused && ImGui::IsItemActive();
        ImGui::SameLine();
        ImGui::ArrowButton("##hold_right", ImGuiDir_Right);
        is_button_held_right_ = is_window_focused && ImGui::IsItemActive();
        ImGui::SameLine();
        draw_drive_speed_selection();
        ImGui::EndDisabled();

        if (is_blocked) {
            ImGui::TextDisabled("Disabled: %s", std::string{availability.block_reason}.c_str());
        } else if (availability.mode == CartControlMode::Drive) {
            ImGui::TextDisabled("Idle: hold Left / Right (keys or buttons) to drive the cart");
        } else {
            ImGui::TextDisabled("Hold upright: Left / Right move the target");
        }
        if (controller_.is_driving()) {
            ImGui::TextColored(kDrivingColor, "Driving");
        }
    }

    // Reads the keys, applies the held direction and sends what is due. Call once per frame,
    // after draw(), also when the Control window is hidden (the arrow keys still work then).
    void update(PendulumLink& link, double now_seconds, bool are_commands_suppressed,
                bool is_window_focused) {
        HoldDirection direction = HoldDirection::None;
        if (!are_commands_suppressed) {
            const bool is_left_held =
                is_button_held_left_ || is_key_held(ImGuiKey_LeftArrow, is_window_focused);
            const bool is_right_held =
                is_button_held_right_ || is_key_held(ImGuiKey_RightArrow, is_window_focused);
            direction = combined_direction(is_left_held, is_right_held);
        }
        controller_.set_hold_direction(direction);
        if (are_commands_suppressed) {
            controller_.release_inputs(link);
        }
        controller_.update(link, now_seconds);
    }

    [[nodiscard]] CartController& controller() { return controller_; }

  private:
    static constexpr ImVec4 kDrivingColor{0.2F, 0.85F, 0.3F, 1.0F};
    static constexpr float kSpeedComboWidthPixels = 90.0F;

    [[nodiscard]] static HoldDirection combined_direction(bool is_left_held, bool is_right_held) {
        if (is_left_held == is_right_held) {
            return HoldDirection::None; // neither, or both: no motion
        }
        return is_left_held ? HoldDirection::Left : HoldDirection::Right;
    }

    // Arrow keys count only with the window focused and no text field being edited.
    [[nodiscard]] static bool is_key_held(ImGuiKey key, bool is_window_focused) {
        return is_window_focused && !ImGui::GetIO().WantTextInput && ImGui::IsKeyDown(key);
    }

    void draw_drive_speed_selection() {
        std::array<char, kSpeedLabelSize> preview{};
        std::snprintf(preview.data(), preview.size(), "%.1f m/s", controller_.drive_speed());
        ImGui::SetNextItemWidth(kSpeedComboWidthPixels);
        if (ImGui::BeginCombo("Drive speed", preview.data())) {
            for (const double choice : kDriveSpeedChoicesMetersPerSecond) {
                std::array<char, kSpeedLabelSize> label{};
                std::snprintf(label.data(), label.size(), "%.1f m/s", choice);
                if (ImGui::Selectable(label.data(), choice == controller_.drive_speed())) {
                    controller_.set_drive_speed(choice);
                }
            }
            ImGui::EndCombo();
        }
    }

    static constexpr std::size_t kSpeedLabelSize = 24;

    CartController controller_;
    bool is_button_held_left_{false};
    bool is_button_held_right_{false};
};
} // namespace pendulum::gui

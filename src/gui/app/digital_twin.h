#pragma once
#include "helpers/entity.h"
#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>

#include <array>
#include <cstddef>
#include <cstdio>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "helpers/light_manager.h"
#include "helpers/orbit_camera.h"
#include "helpers/render_system.h"
#include "helpers/shader.h"
#include "core/cart_control.h"
#include "core/protocol.h"

namespace pendulum::gui {

class DigitalTwin {
  public:
    DigitalTwin()
        : shader_(PENDULUM_SHADER_DIR "/model.vert", PENDULUM_SHADER_DIR "/model.frag"),
          camera_(glm::vec3(0.0F, kCameraTargetHeightMeters, 0.0F), kCameraDistanceMeters,
                  kCameraYawRadians, kCameraPitchRadians) {
        Mesh::initWhiteTexture();

        lights_.setDirLight(glm::vec3(-0.4F, -1.0F, -0.6F), glm::vec3(0.8F, 0.8F, 0.8F));
        lights_.addPointLight(glm::vec3(0.0, -0.5, 0.0), glm::vec3(0.8, 0.8, 0.8));

        entities_.reserve(3);

        Entity& cart = add_entity("cart", PENDULUM_ASSET_DIR "/pendulum/cart.obj");
        Entity& rod = add_entity("rod", PENDULUM_ASSET_DIR "/pendulum/rod.obj");
        add_entity("rail", PENDULUM_ASSET_DIR "/pendulum/rail.obj");

        cart.computeAABB();
        rod.computeAABB();

        // The cart is modeled as a cube centered on its origin, so its half height is the
        // distance from the rail plane to the cart center.
        cart.scale = glm::vec3(1.0F);
        cart.position = glm::vec3(0.0F, cart.aabbMax.y, 0.0F);

        // The rod is modeled hanging down from its top cap, which is the hinge point.
        const glm::vec3 rod_center_meters = (rod.aabbMin + rod.aabbMax) * 0.5F;
        rod.pivot_meters = glm::vec3(rod_center_meters.x, rod.aabbMax.y, rod_center_meters.z);

        update_pose(Telemetry{});
    }

    OrbitCamera& camera() { return camera_; }
    const OrbitCamera& camera() const { return camera_; }

    // Returns the existing entity when the name is already registered.
    Entity& add_entity(const std::string& name, const std::string& model_path) {
        const auto existing = entity_index_by_name_.find(name);
        if (existing != entity_index_by_name_.end()) {
            return entities_[existing->second];
        }

        entities_.emplace_back(model_path, &shader_, name);
        entity_index_by_name_.emplace(name, entities_.size() - 1);
        return entities_.back();
    }

    Entity* find_entity(const std::string& name) {
        const auto index = entity_index_by_name_.find(name);
        if (index == entity_index_by_name_.end()) {
            return nullptr;
        }
        return &entities_[index->second];
    }

    const Entity* find_entity(const std::string& name) const {
        const auto index = entity_index_by_name_.find(name);
        if (index == entity_index_by_name_.end()) {
            return nullptr;
        }
        return &entities_[index->second];
    }

    // Maps SI telemetry onto the scene: the rail runs along Z (+x of the rail is +Z) and the rod
    // tilts about X; a positive angle tips the rod toward +Z.
    void update_pose(const Telemetry& telemetry) {
        Entity* cart = find_entity("cart");
        Entity* rod = find_entity("rod");
        if (cart == nullptr || rod == nullptr) {
            return;
        }

        const float cart_position_meters = static_cast<float>(telemetry.cart_position_meters);
        cart->position.z = cart_position_meters;

        const float cart_top_height_meters = cart->position.y + cart->aabbMax.y * cart->scale.y;
        rod->position = glm::vec3(0.0F, cart_top_height_meters, cart_position_meters);
        rod->rotation.x =
            kRodUprightRotationDegrees + glm::degrees(static_cast<float>(telemetry.rod_angle_radians));
    }

    // Mouse drag orbits and the wheel zooms, only when ImGui is not using the mouse.
    void handle_mouse(const ImGuiIO& io) {
        if (io.WantCaptureMouse) {
            return;
        }
        if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            camera_.orbit(io.MouseDelta.x, io.MouseDelta.y);
        }
        if (io.MouseWheel != 0.0F) {
            camera_.zoom(io.MouseWheel);
        }
    }

    void render(int framebuffer_width_pixels, int framebuffer_height_pixels,
                const Telemetry& current_telemetry) {
        if (framebuffer_width_pixels <= 0 || framebuffer_height_pixels <= 0) {
            return;
        }

        glViewport(0, 0, framebuffer_width_pixels, framebuffer_height_pixels);
        glEnable(GL_DEPTH_TEST);

        const float aspect_ratio = static_cast<float>(framebuffer_width_pixels) /
                                   static_cast<float>(framebuffer_height_pixels);
        update_pose(current_telemetry);
        render_system_.update(entities_, camera_, lights_, aspect_ratio);
    }

    // Marks the soft limit and the hard rail ends on the rail, and warns when the cart is near
    // the soft limit. Drawn with ImGui over the scene, so call it while a frame is being built.
    void draw_rail_limits(int framebuffer_width_pixels, int framebuffer_height_pixels,
                          const Telemetry& current_telemetry) const {
        if (framebuffer_width_pixels <= 0 || framebuffer_height_pixels <= 0) {
            return;
        }
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        const float aspect_ratio = static_cast<float>(framebuffer_width_pixels) /
                                   static_cast<float>(framebuffer_height_pixels);
        const glm::mat4 view_projection =
            camera_.projection_matrix(aspect_ratio) * camera_.view_matrix();
        ImDrawList* draw_list = ImGui::GetBackgroundDrawList();
        const bool is_near_limit = is_near_soft_limit(current_telemetry.cart_position_meters);

        struct Limit {
            float position_meters;
            ImU32 color;
            const char* label;
            float label_rise_pixels; // rail end labels sit above the soft limit labels
        };
        const ImU32 soft_color = is_near_limit ? kSoftLimitNearColor : kSoftLimitColor;
        const std::array<Limit, 4> limits{{
            {-static_cast<float>(kTargetLimitMeters), soft_color, "soft -0.378 m", 0.0F},
            {static_cast<float>(kTargetLimitMeters), soft_color, "soft +0.378 m", 0.0F},
            {-static_cast<float>(kRailHalfTravelMeters), kRailEndColor, "rail end -0.420 m", kRailEndLabelRisePixels},
            {static_cast<float>(kRailHalfTravelMeters), kRailEndColor, "rail end +0.420 m", kRailEndLabelRisePixels},
        }};
        for (const Limit& limit : limits) {
            const std::optional<ImVec2> base_pixels = project_to_screen(
                view_projection, glm::vec3(0.0F, 0.0F, limit.position_meters), viewport);
            const std::optional<ImVec2> top_pixels = project_to_screen(
                view_projection, glm::vec3(0.0F, kRailLimitMarkerHeightMeters, limit.position_meters),
                viewport);
            if (!base_pixels || !top_pixels) {
                continue;
            }
            draw_list->AddLine(*base_pixels, *top_pixels, limit.color, kRailLimitLineWidthPixels);
            draw_list->AddText(ImVec2{top_pixels->x + kRailLimitLabelOffsetPixels,
                                      top_pixels->y - kRailLimitLabelOffsetPixels - limit.label_rise_pixels},
                               limit.color, limit.label);
        }

        if (is_near_limit) {
            std::array<char, kWarningBufferSize> text{};
            std::snprintf(text.data(), text.size(), "CART NEAR RAIL LIMIT (x = %+.3f m)",
                          current_telemetry.cart_position_meters);
            const ImVec2 text_size = ImGui::CalcTextSize(text.data());
            const ImVec2 label_position{
                viewport->WorkPos.x + (viewport->WorkSize.x - text_size.x) * 0.5F,
                viewport->WorkPos.y + kNearLimitLabelTopPixels};
            ImGui::GetForegroundDrawList()->AddText(label_position, kRailEndColor, text.data());
        }
    }

  private:
    static constexpr float kRodUprightRotationDegrees = 180.0F;
    // Side-on default view so that +x of the rail (+Z in the scene) points to the right.
    static constexpr float kCameraTargetHeightMeters = 0.2F;
    static constexpr float kCameraDistanceMeters = 1.6F;
    static constexpr float kCameraYawRadians = 2.62F; // about 150 degrees
    static constexpr float kCameraPitchRadians = 0.26F; // about 15 degrees

    static constexpr float kRailLimitMarkerHeightMeters = 0.12F;
    static constexpr float kRailLimitLineWidthPixels = 2.0F;
    static constexpr float kRailLimitLabelOffsetPixels = 4.0F;
    static constexpr float kRailEndLabelRisePixels = 16.0F;
    static constexpr float kNearLimitLabelTopPixels = 64.0F;
    static constexpr std::size_t kWarningBufferSize = 64;
    static constexpr ImU32 kSoftLimitColor = IM_COL32(255, 190, 40, 200);
    static constexpr ImU32 kSoftLimitNearColor = IM_COL32(255, 120, 20, 255);
    static constexpr ImU32 kRailEndColor = IM_COL32(255, 70, 60, 220);

    // Screen position in pixels of a scene point, or nullopt when it is behind the camera.
    static std::optional<ImVec2> project_to_screen(const glm::mat4& view_projection,
                                                   const glm::vec3& point_meters,
                                                   const ImGuiViewport* viewport) {
        const glm::vec4 clip = view_projection * glm::vec4(point_meters, 1.0F);
        if (clip.w <= 0.0F) {
            return std::nullopt;
        }
        const float ndc_x = clip.x / clip.w;
        const float ndc_y = clip.y / clip.w;
        return ImVec2{viewport->Pos.x + (ndc_x * 0.5F + 0.5F) * viewport->Size.x,
                      viewport->Pos.y + (0.5F - ndc_y * 0.5F) * viewport->Size.y};
    }

    Shader shader_;
    OrbitCamera camera_;
    LightManager lights_;
    RenderSystem render_system_;
    std::vector<Entity> entities_;
    std::unordered_map<std::string, std::size_t> entity_index_by_name_;
};

} // namespace pendulum::gui

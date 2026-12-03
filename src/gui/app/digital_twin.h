#pragma once
#include "helpers/entity.h"
#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "helpers/camera.h"
#include "helpers/light_manager.h"
#include "helpers/render_system.h"
#include "helpers/shader.h"
#include "system_status.h"

namespace pendulum::gui {

class DigitalTwin {
  public:
    DigitalTwin()
        : shader_(PENDULUM_SHADER_DIR "/model.vert", PENDULUM_SHADER_DIR "/model.frag"),
          camera_(glm::vec3(1.773812f, 0.213877f, 0.050505f), 
                  glm::vec3(0.000000f, 1.000000f, 0.000000f), 
                  -179.397202f, -6.589843f) 
    {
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

        update_pose(SystemStatus{});
    }

    Camera& camera() { return camera_; }
    const Camera& camera() const { return camera_; }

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

    // Maps SI telemetry onto the scene: the rail runs along Z and the rod tilts about X.
    void update_pose(const SystemStatus& status) {
        Entity* cart = find_entity("cart");
        Entity* rod = find_entity("rod");
        if (cart == nullptr || rod == nullptr) {
            return;
        }

        const float cart_position_meters = static_cast<float>(status.cart_position_meters);
        cart->position.z = cart_position_meters;

        const float cart_top_height_meters = cart->position.y + cart->aabbMax.y * cart->scale.y;
        rod->position = glm::vec3(0.0F, cart_top_height_meters, cart_position_meters);
        rod->rotation.x =
            kRodUprightRotationDegrees + glm::degrees(static_cast<float>(status.rod_angle_radians));
    }

    void render(GLFWwindow* window, float* dt, int framebuffer_width_pixels,
                int framebuffer_height_pixels, const SystemStatus& current_status) {
        process_input(window, dt);
        if (framebuffer_width_pixels <= 0 || framebuffer_height_pixels <= 0) {
            return;
        }

        glViewport(0, 0, framebuffer_width_pixels, framebuffer_height_pixels);
        glEnable(GL_DEPTH_TEST);

        const float aspect_ratio = static_cast<float>(framebuffer_width_pixels) /
                                   static_cast<float>(framebuffer_height_pixels);
        update_pose(current_status);
        render_system_.update(entities_, camera_, lights_, aspect_ratio);
    }

    void process_input(GLFWwindow* window, const float* dt) {
        if (ImGui::GetIO().WantCaptureKeyboard) {
            return;
        }

        const float cameraSpeed = 0.05f; // adjust accordingly
        if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
            camera_.ProcessKeyboard(FORWARD, *dt);
        if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
            camera_.ProcessKeyboard(BACKWARD, *dt);
        if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
            camera_.ProcessKeyboard(LEFT, *dt);
        if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
            camera_.ProcessKeyboard(RIGHT, *dt);
        if (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS)
            camera_.ProcessKeyboard(UP, *dt);
        if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS)
            camera_.ProcessKeyboard(DOWN, *dt);
        if (glfwGetKey(window, GLFW_KEY_C) == GLFW_RELEASE && 
                glfwGetKey(window, GLFW_KEY_LEFT_ALT) == GLFW_RELEASE) 
        {
            camera_.print_camera_information();
        }

    }

    // GLFW trampoline: recovers the instance from the window, then forwards the event.
    static void cursor_position_callback(GLFWwindow* window, double x_position, double y_position) {
        static_cast<DigitalTwin*>(glfwGetWindowUserPointer(window))
            ->mouse_callback(window, x_position, y_position);
    }

    static void scroll_callback(GLFWwindow* window, double x_offset, double y_offset) {
        static_cast<DigitalTwin*>(glfwGetWindowUserPointer(window))->zoom_camera(y_offset);
    }

    void zoom_camera(double scroll_offset) {
        if (ImGui::GetIO().WantCaptureMouse) {
            return;
        }

        camera_.ProcessMouseScroll(static_cast<float>(scroll_offset));
    }

    void mouse_callback(GLFWwindow* window, double x_position, double y_position) {
        if (ImGui::GetIO().WantCaptureMouse) {
            is_first_mouse_ = true;
            return;
        }

        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) != GLFW_PRESS) {
            is_first_mouse_ = true; // the next drag starts from the new position
            return;
        }

        if (is_first_mouse_) {
            last_cursor_x_ = x_position;
            last_cursor_y_ = y_position;
            is_first_mouse_ = false;
        }

        const float x_offset = static_cast<float>(x_position - last_cursor_x_);
        const float y_offset = static_cast<float>(last_cursor_y_ - y_position);
        last_cursor_x_ = x_position;
        last_cursor_y_ = y_position;
        camera_.ProcessMouseMovement(x_offset, y_offset);
    }

  private:
    static constexpr float kRodUprightRotationDegrees = 180.0F;

    Shader shader_;
    Camera camera_;
    LightManager lights_;
    RenderSystem render_system_;
    std::vector<Entity> entities_;
    std::unordered_map<std::string, std::size_t> entity_index_by_name_;

    bool is_first_mouse_{true};
    double last_cursor_x_{0.0};
    double last_cursor_y_{0.0};
};

} // namespace pendulum::gui

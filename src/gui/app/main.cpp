#include "digital_twin.h"
#include <cassert>
#include <cstddef>
#include <cstdio>
#include <gl.h>
#include <chrono>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include "control.h"
#include "core/pendulum_link.h"
#include "emergency_stop.h"
#include "libserialport_port.h"
#include "plots.h"
#include "telemetry_view.h"

namespace pendulum::gui {
int width = 1920;
int height = 1080;
GLFWwindow* window = nullptr;

namespace {
constexpr float kWarningFontSizePixels = 40.0F;
constexpr float kWarningTopMarginPixels = 12.0F;

// Callback functions for GLFW
void error_callback(int, const char* description) {
    fprintf(stderr, "Error: %s\n", description);
}

void setFrameBufferSizeCallback(GLFWwindow*, int width, int height) {
    glViewport(0, 0, width, height);
}

// Initialization of the context of GLFW & imgui
bool initialize() {
    // glfw
    glfwSetErrorCallback(error_callback);
    if (!glfwInit()) {
        std::cerr << "ERROR::GLFW_INITIALIZE!\n";
        return false;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    // Load OpenGL function pointers
    window = glfwCreateWindow(width, height, "Inverted Pendulum", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "ERROR::WINDOW_INITIALIZE!\n";
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(window);
    gladLoadGL(glfwGetProcAddress);

    glfwSetFramebufferSizeCallback(window, setFrameBufferSizeCallback);

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    // No keyboard/gamepad navigation (it could press command buttons) and no extra OS windows
    // (every window, and the Space e-stop key, must stay inside the main window).
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init();

    return true;
}

void terminate();

constexpr double kExitStopWaitSeconds = 0.2;
constexpr auto kExitPollPause = std::chrono::milliseconds(10);

// Labels the twin when what it shows is demo, stale or missing data.
void draw_data_warning(const TelemetryView& telemetry_view) {
    const std::optional<std::string_view> warning = telemetry_view.data_warning();
    if (!warning) {
        return;
    }
    const std::string text{*warning};
    ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImDrawList* draw_list = ImGui::GetForegroundDrawList(viewport);
    const ImVec2 text_size = ImGui::CalcTextSize(text.c_str());
    const ImVec2 position{viewport->WorkPos.x + (viewport->WorkSize.x - text_size.x) * 0.5F,
                          viewport->WorkPos.y + kWarningTopMarginPixels};
    draw_list->AddText(ImGui::GetFont(), kWarningFontSizePixels, position,
                       IM_COL32(255, 190, 40, 255), text.c_str());
}

// Closing while connected sends an emergency stop and gives it a short bounded chance to go out.
void stop_rig_before_exit(PendulumLink& link) {
    if (link.is_connected()) {
        EmergencyStopOverlay::trigger(link);
        const double deadline_seconds = glfwGetTime() + kExitStopWaitSeconds;
        while (link.is_connected() && link.emergency_stop_status() == EmergencyStopStatus::Sending &&
               glfwGetTime() < deadline_seconds) {
            std::this_thread::sleep_for(kExitPollPause);
            link.poll(glfwGetTime());
        }
    }
    link.disconnect();
}

int run() {
    if (!initialize()) {
        return 1;
    }
    DigitalTwin digital_twin;
    PendulumLink link{std::make_unique<LibSerialPort>()};
    TelemetryView telemetry_view;
    ControlWindow control_window;
    PlotsWindow plots_window;

    while (!glfwWindowShouldClose(window)) {
        const double now_seconds = glfwGetTime();

        link.poll(now_seconds);
        telemetry_view.update(link, now_seconds);

        // On Windows, dragging or resizing the main window pauses this loop; the device's
        // heartbeat watchdog covers that gap.
        int framebuffer_width_pixels = 0;
        int framebuffer_height_pixels = 0;
        glfwGetFramebufferSize(window, &framebuffer_width_pixels, &framebuffer_height_pixels);

        glViewport(0, 0, framebuffer_width_pixels, framebuffer_height_pixels);
        glClearColor(0.08F, 0.09F, 0.11F, 1.0F);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGui::DockSpaceOverViewport(0, nullptr, ImGuiDockNodeFlags_PassthruCentralNode);

        // Space stops the rig at once, whatever ImGui window has focus; the same press must not
        // also hit a button this frame.
        const bool was_emergency_stop_requested = ImGui::IsKeyPressed(ImGuiKey_Space, false);
        if (was_emergency_stop_requested) {
            EmergencyStopOverlay::trigger(link);
        }

        control_window.show(link, telemetry_view, now_seconds, was_emergency_stop_requested);
        plots_window.show(telemetry_view.history(), now_seconds, telemetry_view.data_warning());
        draw_data_warning(telemetry_view);
        EmergencyStopOverlay::draw(link);

        // The twin is drawn after the panels so the mouse capture state is current.
        digital_twin.handle_mouse(ImGui::GetIO());
        digital_twin.render(framebuffer_width_pixels, framebuffer_height_pixels,
                            telemetry_view.latest().value_or(Telemetry{}));

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());


        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    stop_rig_before_exit(link);
    terminate();
    return 0;
}

void terminate() 
{
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
}
} // namespace
} // namespace pendulum::gui

int main() {
    return pendulum::gui::run();
}

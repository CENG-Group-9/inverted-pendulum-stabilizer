#include "digital_twin.h"
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <vector>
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

#include "comparison_window.h"
#include "control.h"
#include "core/command_line_options.h"
#include "core/pendulum_link.h"
#include "core/sim_script.h"
#include "core/session_log.h"
#include "core/session_recorder.h"
#include "core/session_replay.h"
#include "emergency_stop.h"
#include "libserialport_port.h"
#include "plots.h"
#include "recording_window.h"
#include "routing_serial_port.h"
#include "screenshot.h"
#include "telemetry_view.h"

namespace pendulum::gui {
int width = 1920;
int height = 1080;
GLFWwindow* window = nullptr;

namespace {
constexpr float kWarningFontSizePixels = 40.0F;
constexpr float kWarningTopMarginPixels = 12.0F;
constexpr const char* kLayoutFileName = "imgui.ini";
// Screenshot runs are paced like a 60 Hz display so the simulation runs in real time.
constexpr auto kScreenshotFramePeriod = std::chrono::microseconds(16667);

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
    // The window layout is saved to imgui.ini (git-ignored); the first launch starts from the
    // tracked default layout.
    io.IniFilename = kLayoutFileName;
    if (!std::filesystem::exists(kLayoutFileName)) {
        ImGui::LoadIniSettingsFromDisk(PENDULUM_DEFAULT_LAYOUT);
    }

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init();

    return true;
}

void terminate();

// A long frame (a dragged window) must not make the replay jump.
constexpr double kMaximumReplayStepSeconds = 0.1;
constexpr double kExitStopWaitSeconds = 0.2;
constexpr auto kExitPollPause = std::chrono::milliseconds(10);

// Labels the twin when what it shows is simulated, stale or missing data.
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

int run(const CommandLineOptions& options) {
    if (!initialize()) {
        return 1;
    }
    DigitalTwin digital_twin;
    // Declared before the link: they observe it and must outlive it.
    SessionLog session_log;
    SessionRecorder session_recorder;
    SessionReplay session_replay;
    const auto start_time = std::chrono::steady_clock::now();
    PendulumLink link{std::make_unique<RoutingSerialPort>(
        std::make_unique<LibSerialPort>(),
        std::make_unique<SimulatedSerialPort>([start_time] {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
        }))};
    link.add_observer(&session_log);
    link.add_observer(&session_recorder);
    TelemetryView telemetry_view;
    telemetry_view.set_replay(&session_replay);
    ControlWindow control_window;
    PlotsWindow plots_window;
    RecordingWindow recording_window;
    ComparisonWindow comparison_window;
    double previous_frame_seconds = glfwGetTime();

    // Developer flags: only the built-in simulator is ever connected this way.
    SimScript sim_script;
    ScreenshotTarget screenshot_target;
    int rendered_frame_count{0};
    int exit_code{0};
    auto next_frame_time = std::chrono::steady_clock::now();
    if (options.should_simulate && link.connect(kSimulationPortName, glfwGetTime())) {
        telemetry_view.set_simulated(true);
        control_window.adopt_simulation_connection();
    }

    while (!glfwWindowShouldClose(window)) {
        const double now_seconds = glfwGetTime();

        // A dropped real port is retried here; nothing is resent once it is back.
        control_window.update_connection(link, telemetry_view, now_seconds);
        link.poll(now_seconds);
        if (options.should_run_swing_up_script) {
            sim_script.update(link, now_seconds);
        }
        // Replay only drives the views; a connected link takes the views back at once.
        if (link.is_connected()) {
            session_replay.pause();
        } else {
            session_replay.advance(std::min(now_seconds - previous_frame_seconds, kMaximumReplayStepSeconds));
        }
        previous_frame_seconds = now_seconds;
        if (session_recorder.is_recording() && !link.is_connected()) {
            session_recorder.stop(); // the closed link was already written to the file
        }
        session_recorder.update(now_seconds);
        telemetry_view.update(link, now_seconds);

        // On Windows, dragging or resizing the main window pauses this loop; the device's
        // heartbeat watchdog covers that gap.
        int framebuffer_width_pixels = 0;
        int framebuffer_height_pixels = 0;
        glfwGetFramebufferSize(window, &framebuffer_width_pixels, &framebuffer_height_pixels);

        if (options.screenshot_path) {
            screenshot_target.bind(framebuffer_width_pixels, framebuffer_height_pixels);
        }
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

        const bool is_window_focused = glfwGetWindowAttrib(window, GLFW_FOCUSED) == GLFW_TRUE;
        control_window.show(link, telemetry_view, session_recorder, now_seconds,
                            was_emergency_stop_requested, is_window_focused);
        plots_window.show(telemetry_view.history(), telemetry_view.plot_time_seconds(now_seconds),
                          telemetry_view.data_warning());
        recording_window.show(link, session_recorder, session_replay, now_seconds);
        comparison_window.show(session_log, session_replay, now_seconds);
        draw_data_warning(telemetry_view);
        EmergencyStopOverlay::draw(link);

        // The twin is drawn after the panels so the mouse capture state is current.
        digital_twin.handle_mouse(ImGui::GetIO());
        const Telemetry shown_telemetry = telemetry_view.latest().value_or(Telemetry{});
        digital_twin.render(framebuffer_width_pixels, framebuffer_height_pixels, shown_telemetry);
        digital_twin.draw_rail_limits(framebuffer_width_pixels, framebuffer_height_pixels,
                                      shown_telemetry);

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        if (options.screenshot_path) {
            ++rendered_frame_count;
            if (rendered_frame_count >= options.frame_count) {
                if (!screenshot_target.save_png(*options.screenshot_path)) {
                    std::cerr << "Could not write " << *options.screenshot_path << "\n";
                    exit_code = 3;
                } else {
                    std::cout << "Saved " << *options.screenshot_path << "\n";
                }
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            }
            screenshot_target.present();
            next_frame_time += kScreenshotFramePeriod;
            std::this_thread::sleep_until(next_frame_time);
        }

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    stop_rig_before_exit(link);
    session_recorder.stop();
    link.remove_observer(&session_log);
    link.remove_observer(&session_recorder);
    terminate();
    return exit_code;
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

int main(int argc, char** argv) {
    const std::vector<std::string> arguments(argv + 1, argv + argc);
    const pendulum::gui::CommandLineOptions options = pendulum::gui::parse_command_line(arguments);
    if (!options.is_valid()) {
        std::cerr << options.error << "\n";
        return 2;
    }
    return pendulum::gui::run(options);
}

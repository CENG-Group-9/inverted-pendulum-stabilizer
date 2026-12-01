#pragma once
#include <array>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <imgui.h>

#include "connection_panel.h"
#include "core/pendulum_link.h"
#include "core/recordings_folder.h"
#include "core/session_recorder.h"
#include "core/session_replay.h"
#include "control.h"

namespace pendulum::gui {
// The "Recording" window: record the live link to a CSV file, and replay a file into the views.
// Replay never touches a device: it is only available while no link is connected.
class RecordingWindow {
  public:
    RecordingWindow() { refresh_files(); }

    void show(PendulumLink& link, SessionRecorder& recorder, SessionReplay& replay,
              double now_seconds, bool* is_open = nullptr) {
        ImGui::SetNextWindowSize(ImVec2{kWindowWidthPixels, kWindowHeightPixels},
                                 ImGuiCond_FirstUseEver);
        if (!ImGui::Begin("Recording", is_open)) {
            ImGui::End();
            return;
        }
        ImGui::SeparatorText("Record");
        draw_recording(link, recorder, now_seconds);
        ImGui::SeparatorText("Replay");
        draw_replay(link, replay);
        ImGui::End();
    }

  private:
    static constexpr float kWindowWidthPixels = 420.0F;
    static constexpr float kWindowHeightPixels = 480.0F;
    static constexpr int kListRows = 6;
    static constexpr ImVec4 kRecordingColor{1.0F, 0.15F, 0.15F, 1.0F};
    static constexpr ImVec4 kProblemColor{1.0F, 0.4F, 0.3F, 1.0F};

    void draw_recording(PendulumLink& link, SessionRecorder& recorder, double now_seconds) {
        if (recorder.is_recording()) {
            if (ImGui::Button("Stop")) {
                recorder.stop();
                refresh_files();
            }
            ImGui::TextColored(kRecordingColor, "REC %s", format_elapsed(recorder.elapsed_seconds()).c_str());
        } else {
            ImGui::BeginDisabled(!link.is_connected());
            if (ImGui::Button("Record")) {
                const std::filesystem::path file_path =
                    recordings_folder() /
                    timestamped_file_name(recording_prefix_for_source(link.source()),
                                          local_time_now());
                [[maybe_unused]] const bool is_started = recorder.start(
                    file_path, now_seconds,
                    RecordingStartState{link.mode(), link.confirmed_controller(), link.source()});
                refresh_files();
            }
            ImGui::EndDisabled();
            if (!link.is_connected()) {
                ImGui::TextDisabled("Connect to a device or the simulator to record");
            }
        }
        if (!recorder.file_name().empty()) {
            ImGui::Text("File: %s", recorder.file_name().c_str());
            ImGui::Text("Samples: %zu   Events: %zu", recorder.sample_count(),
                        recorder.event_count());
        }
        if (!recorder.error().empty()) {
            ImGui::TextColored(kProblemColor, "%s", recorder.error().c_str());
        }
    }

    void draw_replay(const PendulumLink& link, SessionReplay& replay) {
        if (link.is_connected()) {
            replay.pause();
            ImGui::TextDisabled("Replay is off while a device or the simulator is connected");
            return;
        }
        if (ImGui::Button("Refresh")) {
            refresh_files();
        }
        ImGui::SameLine();
        ImGui::TextDisabled("%s/", kRecordingsFolderName);
        if (ImGui::BeginListBox("##recordings",
                                ImVec2{-1.0F, ImGui::GetTextLineHeightWithSpacing() * kListRows})) {
            for (std::size_t index = 0; index < files_.size(); ++index) {
                if (ImGui::Selectable(files_[index].c_str(), index == selected_index_)) {
                    selected_index_ = index;
                }
            }
            ImGui::EndListBox();
        }
        ImGui::BeginDisabled(selected_index_ >= files_.size());
        if (ImGui::Button("Load")) {
            const ReplayLoadResult result = replay.load(recordings_folder() / files_[selected_index_]);
            load_message_ = result.is_loaded
                                ? "Loaded " + files_[selected_index_] + ", skipped " +
                                      std::to_string(result.skipped_row_count) + " bad rows"
                                : result.error;
            is_load_failed_ = !result.is_loaded;
        }
        ImGui::EndDisabled();
        if (!load_message_.empty()) {
            ImGui::TextColored(is_load_failed_ ? kProblemColor : ImVec4{0.7F, 0.7F, 0.7F, 1.0F},
                               "%s", load_message_.c_str());
        }
        if (!replay.is_loaded()) {
            return;
        }
        draw_replay_controls(replay);
    }

    static void draw_replay_controls(SessionReplay& replay) {
        ImGui::Separator();
        ImGui::Text("Replaying %s", replay.file_name().c_str());
        ImGui::Text("Source: %s", replay.source().c_str());
        if (ImGui::Button(replay.is_playing() ? "Pause" : "Play")) {
            if (replay.is_playing()) {
                replay.pause();
            } else {
                replay.play();
            }
        }
        for (const double speed : {0.5, 1.0, 2.0, 4.0}) {
            ImGui::SameLine();
            const std::string label = format_speed(speed);
            if (ImGui::RadioButton(label.c_str(), replay.speed() == speed)) {
                replay.set_speed(speed);
            }
        }
        float position_seconds = static_cast<float>(replay.position_seconds());
        ImGui::SetNextItemWidth(-1.0F);
        if (replay.end_seconds() > replay.begin_seconds() &&
            ImGui::SliderFloat("##position", &position_seconds,
                               static_cast<float>(replay.begin_seconds()),
                               static_cast<float>(replay.end_seconds()), "%.1f s")) {
            replay.seek(static_cast<double>(position_seconds));
        }
        const std::optional<PendulumMode> mode = replay.mode();
        ImGui::Text("Mode: %s", mode ? std::string{mode_label(*mode)}.c_str() : "unknown");
        if (const std::optional<std::string> fault = replay.last_fault()) {
            ImGui::TextColored(kProblemColor, "Fault so far: %s", fault->c_str());
        }
        if (replay.skipped_row_count() > 0) {
            ImGui::TextDisabled("%zu malformed rows were skipped", replay.skipped_row_count());
        }
        if (ImGui::Button("Close replay")) {
            replay.clear();
        }
    }

    [[nodiscard]] static std::string format_speed(double speed) {
        constexpr std::size_t kBufferSize = 16;
        std::array<char, kBufferSize> buffer{};
        std::snprintf(buffer.data(), buffer.size(), "%gx", speed);
        return buffer.data();
    }

    void refresh_files() {
        files_ = list_recording_files(recordings_folder());
        if (selected_index_ >= files_.size()) {
            selected_index_ = 0;
        }
    }

    std::vector<std::string> files_;
    std::size_t selected_index_{0};
    std::string load_message_;
    bool is_load_failed_{false};
};
} // namespace pendulum::gui

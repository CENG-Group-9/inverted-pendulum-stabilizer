#pragma once
#include <ctime>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace pendulum::gui {
inline constexpr const char* kRecordingsFolderName = "recordings";
inline constexpr std::string_view kRecordingFilePrefix = "pendulum_";
// Recordings of the built-in simulator, so they are never mistaken for the rig's.
inline constexpr std::string_view kSimulationRecordingFilePrefix = "sim_";
inline constexpr std::string_view kComparisonFilePrefix = "comparison_";

// "recordings" in the working directory; created when a file is written there.
[[nodiscard]] std::filesystem::path recordings_folder();
// "<prefix>YYYYMMDD_HHMMSS.csv".
[[nodiscard]] std::string timestamped_file_name(std::string_view prefix, const std::tm& local_time);
[[nodiscard]] std::tm local_time_now();
// Names of the recordings (pendulum_*.csv and sim_*.csv) in the folder, newest first; empty when it is missing.
[[nodiscard]] std::vector<std::string> list_recording_files(const std::filesystem::path& folder);
// The recording file name prefix for a data source ("simulation" gets sim_).
[[nodiscard]] std::string_view recording_prefix_for_source(std::string_view source);
// file_path itself when it is free, else the same name with _2, _3, ... before ".csv".
[[nodiscard]] std::filesystem::path unused_file_path(const std::filesystem::path& file_path);
// Creates the folder and writes the file; returns an error text, empty on success.
[[nodiscard]] std::string write_text_file(const std::filesystem::path& file_path,
                                          std::string_view text);
} // namespace pendulum::gui

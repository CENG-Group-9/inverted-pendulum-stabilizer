#include "core/recordings_folder.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <system_error>

namespace pendulum::gui {
namespace {
constexpr std::size_t kNameBufferSize = 64;
constexpr std::string_view kCsvExtension = ".csv";
} // namespace

std::filesystem::path recordings_folder() { return std::filesystem::path{kRecordingsFolderName}; }

std::string timestamped_file_name(std::string_view prefix, const std::tm& local_time) {
    std::array<char, kNameBufferSize> stamp{};
    std::strftime(stamp.data(), stamp.size(), "%Y%m%d_%H%M%S", &local_time);
    return std::string{prefix} + stamp.data() + std::string{kCsvExtension};
}

std::tm local_time_now() {
    const std::time_t now = std::time(nullptr);
    return *std::localtime(&now);
}

std::vector<std::string> list_recording_files(const std::filesystem::path& folder) {
    std::vector<std::string> names;
    std::error_code error;
    for (std::filesystem::directory_iterator entry{folder, error};
         !error && entry != std::filesystem::directory_iterator{}; entry.increment(error)) {
        const std::string name = entry->path().filename().string();
        if (entry->is_regular_file(error) &&
            (name.starts_with(kRecordingFilePrefix) ||
             name.starts_with(kSimulationRecordingFilePrefix)) &&
            name.ends_with(kCsvExtension)) {
            names.push_back(name);
        }
    }
    std::ranges::sort(names, std::greater<>{});
    return names;
}

std::string_view recording_prefix_for_source(std::string_view source) {
    return source == "simulation" ? kSimulationRecordingFilePrefix : kRecordingFilePrefix;
}

std::filesystem::path unused_file_path(const std::filesystem::path& file_path) {
    std::error_code error;
    if (!std::filesystem::exists(file_path, error)) {
        return file_path;
    }
    for (int copy_number = 2;; ++copy_number) {
        std::filesystem::path candidate = file_path;
        candidate.replace_filename(file_path.stem().string() + "_" + std::to_string(copy_number) +
                                   file_path.extension().string());
        if (!std::filesystem::exists(candidate, error)) {
            return candidate;
        }
    }
}

std::string write_text_file(const std::filesystem::path& file_path, std::string_view text) {
    std::error_code error;
    if (file_path.has_parent_path()) {
        std::filesystem::create_directories(file_path.parent_path(), error);
    }
    if (error) {
        return "Could not create folder " + file_path.parent_path().string() + ": " +
               error.message();
    }
    std::ofstream file{file_path, std::ios::out | std::ios::trunc | std::ios::binary};
    file << text;
    file.flush();
    if (!file) {
        return "Could not write " + file_path.string();
    }
    return {};
}
} // namespace pendulum::gui

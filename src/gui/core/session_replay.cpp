#include "core/session_replay.h"

#include <algorithm>
#include <fstream>
#include <string>
#include <system_error>
#include <utility>

#include "core/pendulum_link.h"
#include "core/recording_format.h"

namespace pendulum::gui {
namespace {
bool is_earlier(const SessionEvent& event, double time_seconds) {
    return event.time_seconds <= time_seconds;
}
} // namespace

ReplayLoadResult SessionReplay::load(const std::filesystem::path& file_path) {
    std::ifstream file{file_path, std::ios::in | std::ios::binary};
    if (!file) {
        return ReplayLoadResult{.error = "Could not open " + file_path.string()};
    }
    std::error_code size_error;
    const std::uintmax_t size_bytes = std::filesystem::file_size(file_path, size_error);
    if (!size_error && size_bytes > kMaximumReplayFileBytes) {
        return ReplayLoadResult{.error = "File too large to replay: " +
                                         std::to_string(size_bytes / (1024 * 1024)) +
                                         " MB (limit " +
                                         std::to_string(kMaximumReplayFileBytes / (1024 * 1024)) +
                                         " MB)"};
    }
    return load_from_stream(file, file_path.filename().string());
}

ReplayLoadResult SessionReplay::load_from_stream(std::istream& stream, const std::string& name) {
    std::string version_line;
    std::string columns_line;
    std::getline(stream, version_line);
    std::getline(stream, columns_line);
    switch (check_recording_header(version_line, columns_line)) {
    case RecordingHeaderStatus::Valid:
        break;
    case RecordingHeaderStatus::NotARecording:
        return ReplayLoadResult{.error = "Not a pendulum recording"};
    case RecordingHeaderStatus::UnsupportedVersion:
        return ReplayLoadResult{.error = "Unsupported recording version (expected " +
                                         std::to_string(kRecordingFormatVersion) + ")"};
    case RecordingHeaderStatus::WrongColumns:
        return ReplayLoadResult{.error = "Unexpected columns in the recording header"};
    }

    SessionData loaded;
    loaded.source = recording_header_source(version_line);
    std::size_t skipped_row_count{0};
    std::string line;
    while (std::getline(stream, line)) {
        if (line.empty() || line == "\r") {
            continue;
        }
        const std::optional<RecordingRow> row = parse_recording_row(line);
        if (!row) {
            ++skipped_row_count;
        } else if (const auto* telemetry = std::get_if<Telemetry>(&*row)) {
            loaded.samples.push_back(*telemetry);
        } else {
            loaded.events.push_back(std::get<SessionEvent>(*row));
        }
    }
    if (loaded.samples.empty()) {
        return ReplayLoadResult{.error = "No telemetry rows in the recording",
                                .skipped_row_count = skipped_row_count};
    }
    std::ranges::stable_sort(loaded.samples, {}, &Telemetry::time_seconds);
    std::ranges::stable_sort(loaded.events, {}, &SessionEvent::time_seconds);

    data_ = std::move(loaded);
    file_name_ = name;
    skipped_row_count_ = skipped_row_count;
    is_loaded_ = true;
    ++load_generation_;
    begin_seconds_ = data_.samples.front().time_seconds;
    end_seconds_ = data_.samples.back().time_seconds;
    is_playing_ = false;
    history_ = RingBuffer<Telemetry>{PendulumLink::kHistoryCapacity}; // same window as the live link
    history_sample_count_ = 0;
    position_seconds_ = begin_seconds_;
    sync_history();
    return ReplayLoadResult{.is_loaded = true, .error = {}, .skipped_row_count = skipped_row_count};
}

void SessionReplay::clear() {
    is_loaded_ = false;
    is_playing_ = false;
    data_ = SessionData{};
    file_name_.clear();
    skipped_row_count_ = 0;
    history_ = RingBuffer<Telemetry>{1};
    history_sample_count_ = 0;
    begin_seconds_ = 0.0;
    end_seconds_ = 0.0;
    position_seconds_ = 0.0;
}

void SessionReplay::play() {
    if (!is_loaded_) {
        return;
    }
    if (position_seconds_ >= end_seconds_) {
        seek(begin_seconds_); // playing from the end starts over
    }
    is_playing_ = true;
}

void SessionReplay::set_speed(double speed) {
    speed_ = std::clamp(speed, kMinimumSpeed, kMaximumSpeed);
}

void SessionReplay::seek(double position_seconds) {
    if (!is_loaded_) {
        return;
    }
    position_seconds_ = std::clamp(position_seconds, begin_seconds_, end_seconds_);
    sync_history();
}

void SessionReplay::advance(double elapsed_real_seconds) {
    if (!is_loaded_ || !is_playing_ || elapsed_real_seconds <= 0.0) {
        return;
    }
    seek(position_seconds_ + elapsed_real_seconds * speed_);
    if (position_seconds_ >= end_seconds_) {
        is_playing_ = false;
    }
}

std::optional<Telemetry> SessionReplay::latest_sample() const {
    const std::size_t count = visible_sample_count();
    if (count == 0) {
        return std::nullopt;
    }
    return data_.samples[count - 1];
}

std::optional<PendulumMode> SessionReplay::mode() const {
    const auto after_position = std::ranges::partition_point(
        data_.events, [this](const SessionEvent& event) {
            return is_earlier(event, position_seconds_);
        });
    for (auto event = after_position; event != data_.events.begin();) {
        --event;
        if (const auto* mode_line = std::get_if<ModeLine>(&event->payload)) {
            return mode_line->mode;
        }
    }
    return std::nullopt;
}

std::optional<std::string> SessionReplay::last_fault() const {
    const auto after_position = std::ranges::partition_point(
        data_.events, [this](const SessionEvent& event) {
            return is_earlier(event, position_seconds_);
        });
    for (auto event = after_position; event != data_.events.begin();) {
        --event;
        if (const auto* fault_line = std::get_if<FaultLine>(&event->payload)) {
            return fault_line->name;
        }
    }
    return std::nullopt;
}

std::size_t SessionReplay::visible_sample_count() const {
    const auto after_position = std::ranges::upper_bound(data_.samples, position_seconds_, {},
                                                         &Telemetry::time_seconds);
    return static_cast<std::size_t>(after_position - data_.samples.begin());
}

void SessionReplay::sync_history() {
    const std::size_t count = visible_sample_count();
    if (count == history_sample_count_) {
        return;
    }
    if (count > history_sample_count_ && count - history_sample_count_ < history_.capacity()) {
        for (std::size_t index = history_sample_count_; index < count; ++index) {
            history_.push(data_.samples[index]);
        }
    } else {
        history_.clear();
        const std::size_t first_index =
            count > history_.capacity() ? count - history_.capacity() : 0;
        for (std::size_t index = first_index; index < count; ++index) {
            history_.push(data_.samples[index]);
        }
    }
    history_sample_count_ = count;
}
} // namespace pendulum::gui

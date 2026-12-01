#include "core/session_recorder.h"

#include <algorithm>
#include <system_error>
#include <utility>

#include "core/recording_format.h"
#include "core/recordings_folder.h"
#include "core/session_data.h"

namespace pendulum::gui {
namespace {
// Id of the command and ack rows that note the controller already confirmed at the start.
constexpr int kStartStateCommandId = 0;
} // namespace

bool SessionRecorder::start(const std::filesystem::path& requested_path, double origin_seconds,
                            const RecordingStartState& start_state) {
    stop();
    error_.clear();
    bytes_written_ = 0;
    std::error_code directory_error;
    if (requested_path.has_parent_path()) {
        std::filesystem::create_directories(requested_path.parent_path(), directory_error);
    }
    const std::filesystem::path file_path =
        directory_error ? requested_path : unused_file_path(requested_path);
    file_name_ = file_path.filename().string();
    sample_count_ = 0;
    event_count_ = 0;
    if (directory_error) {
        fail("Could not create folder " + file_path.parent_path().string() + ": " +
             directory_error.message());
        return false;
    }
    file_.open(file_path, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!file_) {
        fail("Could not open " + file_path.string() + " for writing");
        return false;
    }
    origin_seconds_ = origin_seconds;
    latest_seconds_ = origin_seconds;
    last_flush_seconds_ = origin_seconds;
    is_recording_ = true;
    write_text(recording_header_text(start_state.source));
    if (start_state.mode) {
        write_event(origin_seconds, ModeLine{*start_state.mode});
    }
    if (start_state.confirmed_controller) {
        write_event(origin_seconds, Command{.id = kStartStateCommandId,
                                            .kind = CommandKind::SetController,
                                            .controller = *start_state.confirmed_controller});
        write_event(origin_seconds, Ack{kStartStateCommandId, true, {}});
    }
    return is_recording_;
}

void SessionRecorder::stop() {
    if (!file_.is_open()) {
        is_recording_ = false;
        return;
    }
    is_recording_ = false;
    file_.flush();
    const bool is_flushed = static_cast<bool>(file_);
    file_.close();
    if (!is_flushed && error_.empty()) {
        error_ = "Writing " + file_name_ + " failed; the file may be incomplete";
    }
}

void SessionRecorder::update(double now_seconds) {
    if (!is_recording_) {
        return;
    }
    latest_seconds_ = std::max(latest_seconds_, now_seconds);
    if (now_seconds - last_flush_seconds_ >= kFlushIntervalSeconds) {
        last_flush_seconds_ = now_seconds;
        file_.flush();
        if (!file_) {
            fail("Writing " + file_name_ + " failed; recording stopped");
        }
    }
}

void SessionRecorder::on_telemetry(const Telemetry& telemetry) {
    if (!is_recording_) {
        return;
    }
    Telemetry relative_telemetry = telemetry;
    relative_telemetry.time_seconds = relative_seconds(telemetry.time_seconds);
    latest_seconds_ = std::max(latest_seconds_, telemetry.time_seconds);
    write_text(encode_telemetry_row(relative_telemetry));
    ++sample_count_;
}

void SessionRecorder::on_command_sent(const Command& command, double time_seconds) {
    write_event(time_seconds, command);
}

void SessionRecorder::on_ack(const Ack& ack, double time_seconds) { write_event(time_seconds, ack); }

void SessionRecorder::on_mode(PendulumMode mode, double time_seconds) {
    write_event(time_seconds, ModeLine{mode});
}

void SessionRecorder::on_fault(const std::string& fault_name, double time_seconds) {
    write_event(time_seconds, FaultLine{fault_name});
}

void SessionRecorder::on_link_closed(double time_seconds) {
    write_event(time_seconds, FaultLine{kLinkClosedFaultName});
}

void SessionRecorder::write_event(double time_seconds, SessionEventPayload payload) {
    if (!is_recording_) {
        return;
    }
    latest_seconds_ = std::max(latest_seconds_, time_seconds);
    write_text(encode_event_row(SessionEvent{relative_seconds(time_seconds), std::move(payload)}));
    ++event_count_;
}

void SessionRecorder::write_text(const std::string& text) {
    file_ << text;
    bytes_written_ += text.size();
    if (bytes_written_ > maximum_file_bytes_) {
        fail("Recording stopped: " + file_name_ + " reached the size limit of " +
             std::to_string(maximum_file_bytes_ / (1024 * 1024)) + " MB");
        return;
    }
    if (!file_) {
        fail("Writing " + file_name_ + " failed; recording stopped");
    }
}

void SessionRecorder::fail(const std::string& reason) {
    error_ = reason;
    is_recording_ = false;
    if (file_.is_open()) {
        file_.close();
    }
}

double SessionRecorder::relative_seconds(double time_seconds) const {
    return std::max(0.0, time_seconds - origin_seconds_);
}
} // namespace pendulum::gui

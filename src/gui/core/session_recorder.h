#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#include "core/link_observer.h"
#include "core/protocol.h"
#include "core/session_data.h"

namespace pendulum::gui {
// What the device is already doing when a recording starts, so the file is self-contained.
struct RecordingStartState {
    std::optional<PendulumMode> mode;
    std::optional<ControllerKind> confirmed_controller;
    std::string source{kUnknownSource}; // "simulation" or "serial:<port>"
};

// Writes the link's telemetry and events to one CSV file (see recording_format.h). Disk errors
// stop the recording and show up in error(); nothing here throws.
class SessionRecorder final : public ILinkObserver {
  public:
    static constexpr double kFlushIntervalSeconds = 1.0;
    // A recording stops (with a message in error()) when its file reaches this size.
    static constexpr std::uintmax_t kMaximumFileBytes = 500ULL * 1024 * 1024;

    // Creates the file (and its folder); times in the file count from origin_seconds. A file with
    // the same name is never overwritten: _2, _3, ... is added to the name (see file_name()).
    [[nodiscard]] bool start(const std::filesystem::path& file_path, double origin_seconds,
                             const RecordingStartState& start_state);
    // For tests: the size limit defaults to kMaximumFileBytes.
    void set_maximum_file_bytes(std::uintmax_t maximum_bytes) { maximum_file_bytes_ = maximum_bytes; }
    // Flushes and closes the file.
    void stop();
    // Call once per frame: tracks elapsed time and flushes about once a second.
    void update(double now_seconds);

    [[nodiscard]] bool is_recording() const { return is_recording_; }
    [[nodiscard]] std::size_t sample_count() const { return sample_count_; }
    [[nodiscard]] std::size_t event_count() const { return event_count_; }
    [[nodiscard]] double elapsed_seconds() const { return latest_seconds_ - origin_seconds_; }
    // File name of the current or last recording; empty before the first one.
    [[nodiscard]] const std::string& file_name() const { return file_name_; }
    // Why the last start or recording failed; empty when all went well.
    [[nodiscard]] const std::string& error() const { return error_; }

    void on_telemetry(const Telemetry& telemetry) override;
    void on_command_sent(const Command& command, double time_seconds) override;
    void on_ack(const Ack& ack, double time_seconds) override;
    void on_mode(PendulumMode mode, double time_seconds) override;
    void on_fault(const std::string& fault_name, double time_seconds) override;
    void on_link_closed(double time_seconds) override;

  private:
    void write_event(double time_seconds, SessionEventPayload payload);
    void write_text(const std::string& text);
    void fail(const std::string& reason);
    [[nodiscard]] double relative_seconds(double time_seconds) const;

    std::ofstream file_;
    bool is_recording_{false};
    double origin_seconds_{0.0};
    double latest_seconds_{0.0};
    double last_flush_seconds_{0.0};
    std::size_t sample_count_{0};
    std::size_t event_count_{0};
    std::uintmax_t bytes_written_{0};
    std::uintmax_t maximum_file_bytes_{kMaximumFileBytes};
    std::string file_name_;
    std::string error_;
};
} // namespace pendulum::gui

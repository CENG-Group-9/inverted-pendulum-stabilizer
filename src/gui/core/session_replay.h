#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <istream>
#include <optional>
#include <string>

#include "core/protocol.h"
#include "core/ring_buffer.h"
#include "core/session_data.h"

namespace pendulum::gui {
// Files larger than this are refused: the whole file is held in memory.
inline constexpr std::uintmax_t kMaximumReplayFileBytes = 200ULL * 1024 * 1024;

struct ReplayLoadResult {
    bool is_loaded{false};
    std::string error; // why the file was refused; empty when loaded
    std::size_t skipped_row_count{0}; // malformed rows that were left out
};

// Plays a recording back like a live link would: the current sample, a history window for the
// plots and the mode at that time. It only reads data and never talks to a device.
class SessionReplay {
  public:
    static constexpr double kMinimumSpeed = 0.5;
    static constexpr double kMaximumSpeed = 4.0;

    SessionReplay() = default;

    // Keeps the previous replay when the file is refused. A bad row is skipped and counted.
    [[nodiscard]] ReplayLoadResult load(const std::filesystem::path& file_path);
    [[nodiscard]] ReplayLoadResult load_from_stream(std::istream& stream, const std::string& name);
    void clear();

    [[nodiscard]] bool is_loaded() const { return is_loaded_; }
    [[nodiscard]] const std::string& file_name() const { return file_name_; }
    [[nodiscard]] const SessionData& data() const { return data_; }
    // "simulation", "serial:<port>" or "unknown" (older files); empty when nothing is loaded.
    [[nodiscard]] const std::string& source() const { return data_.source; }
    [[nodiscard]] std::size_t skipped_row_count() const { return skipped_row_count_; }
    // Grows with every successful load, so views can tell when to recompute.
    [[nodiscard]] unsigned load_generation() const { return load_generation_; }
    [[nodiscard]] double begin_seconds() const { return begin_seconds_; }
    [[nodiscard]] double end_seconds() const { return end_seconds_; }

    void play();
    void pause() { is_playing_ = false; }
    [[nodiscard]] bool is_playing() const { return is_playing_; }
    // Clamped to [kMinimumSpeed, kMaximumSpeed].
    void set_speed(double speed);
    [[nodiscard]] double speed() const { return speed_; }
    // Moves to a file time, clamped to the recording.
    void seek(double position_seconds);
    // Advances by real elapsed time times the speed while playing; pauses at the end.
    void advance(double elapsed_real_seconds);
    [[nodiscard]] double position_seconds() const { return position_seconds_; }

    // The newest sample at or before the position; nullopt when there is none yet.
    [[nodiscard]] std::optional<Telemetry> latest_sample() const;
    // The samples up to the position (the newest PendulumLink::kHistoryCapacity of them).
    [[nodiscard]] const RingBuffer<Telemetry>& history() const { return history_; }
    [[nodiscard]] std::optional<PendulumMode> mode() const;
    [[nodiscard]] std::optional<std::string> last_fault() const;

  private:
    // Number of samples at or before the position.
    [[nodiscard]] std::size_t visible_sample_count() const;
    void sync_history();

    bool is_loaded_{false};
    std::string file_name_;
    SessionData data_;
    std::size_t skipped_row_count_{0};
    unsigned load_generation_{0};
    double begin_seconds_{0.0};
    double end_seconds_{0.0};
    bool is_playing_{false};
    double speed_{1.0};
    double position_seconds_{0.0};
    RingBuffer<Telemetry> history_{1};
    std::size_t history_sample_count_{0};
};
} // namespace pendulum::gui

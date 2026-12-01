#pragma once
#include <optional>
#include <string_view>

#include "core/pendulum_link.h"
#include "core/ring_buffer.h"
#include "core/session_replay.h"

namespace pendulum::gui {
// Chooses what the UI shows: the link's telemetry, labelled when it comes from the simulator, or
// a loaded replay while no link is connected. A connected link always wins over a replay.
class TelemetryView {
  public:
    // Marks the connected link as the built-in simulator, so its data is labelled as simulated.
    void set_simulated(bool is_simulated) { is_simulated_ = is_simulated; }
    [[nodiscard]] bool is_simulated() const { return is_simulated_; }

    void set_replay(const SessionReplay* replay) { replay_ = replay; }

    void update(const PendulumLink& link, double) {
        link_ = &link;
        is_replaying_ = replay_ != nullptr && replay_->is_loaded() && !link.is_connected();
    }

    [[nodiscard]] bool is_replaying() const { return is_replaying_; }

    // The time the plots scroll with: the replay position while replaying, else the live time.
    [[nodiscard]] double plot_time_seconds(double live_seconds) const {
        return is_replaying_ ? replay_->position_seconds() : live_seconds;
    }

    [[nodiscard]] std::optional<Telemetry> latest() const {
        if (is_replaying_) {
            return replay_->latest_sample();
        }
        return link_ != nullptr ? link_->latest_telemetry() : std::nullopt;
    }

    // Why the shown data is not live device data, or nullopt when it is.
    [[nodiscard]] std::optional<std::string_view> data_warning() const {
        if (is_replaying_) {
            return "REPLAY";
        }
        if (link_ == nullptr || link_->state() == LinkState::Disconnected ||
            link_->state() == LinkState::Open) {
            return "NO DATA";
        }
        if (link_->state() == LinkState::Stale) {
            return "STALE DATA";
        }
        if (is_simulated_) {
            return "SIMULATION";
        }
        return std::nullopt;
    }

    [[nodiscard]] const RingBuffer<Telemetry>& history() const {
        if (is_replaying_) {
            return replay_->history();
        }
        return link_ != nullptr ? link_->telemetry_history() : empty_history_;
    }

  private:
    bool is_simulated_{false};
    bool is_replaying_{false};
    const PendulumLink* link_{nullptr};
    const SessionReplay* replay_{nullptr};
    RingBuffer<Telemetry> empty_history_{1};
};
} // namespace pendulum::gui

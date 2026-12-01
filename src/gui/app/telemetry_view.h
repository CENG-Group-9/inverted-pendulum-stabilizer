#pragma once
#include <optional>
#include <string_view>

#include "core/demo_telemetry.h"
#include "core/pendulum_link.h"
#include "core/ring_buffer.h"

namespace pendulum::gui {
// Chooses what the UI shows: the link's telemetry, or synthetic demo data when demo is on.
class TelemetryView {
  public:
    void set_demo_enabled(bool is_enabled) {
        if (is_enabled && !is_demo_enabled_) {
            demo_history_.clear();
        }
        is_demo_enabled_ = is_enabled;
    }

    [[nodiscard]] bool is_demo_enabled() const { return is_demo_enabled_; }

    void update(const PendulumLink& link, double now_seconds) {
        link_ = &link;
        if (!is_demo_enabled_) {
            return;
        }
        demo_history_.push(demo_telemetry(now_seconds));
    }

    [[nodiscard]] std::optional<Telemetry> latest() const {
        if (is_demo_enabled_) {
            return demo_history_.is_empty() ? std::nullopt
                                            : std::optional<Telemetry>{demo_history_.at(
                                                  demo_history_.size() - 1)};
        }
        return link_ != nullptr ? link_->latest_telemetry() : std::nullopt;
    }

    // Why the shown data is not live device data, or nullopt when it is.
    [[nodiscard]] std::optional<std::string_view> data_warning() const {
        if (is_demo_enabled_) {
            return "DEMO DATA";
        }
        if (link_ == nullptr || link_->state() == LinkState::Disconnected ||
            link_->state() == LinkState::Open) {
            return "NO DATA";
        }
        if (link_->state() == LinkState::Stale) {
            return "STALE DATA";
        }
        return std::nullopt;
    }

    [[nodiscard]] const RingBuffer<Telemetry>& history() const {
        if (is_demo_enabled_ || link_ == nullptr) {
            return demo_history_;
        }
        return link_->telemetry_history();
    }

  private:
    bool is_demo_enabled_{false};
    const PendulumLink* link_{nullptr};
    RingBuffer<Telemetry> demo_history_{PendulumLink::kHistoryCapacity};
};
} // namespace pendulum::gui

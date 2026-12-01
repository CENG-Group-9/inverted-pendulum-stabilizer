#pragma once
#include <optional>

#include "core/pendulum_link.h"

namespace pendulum::gui {
// Scripted start of a swing-up for visual checks: selects lqr, waits for the device to confirm,
// then sends swing_up, all through the normal PendulumLink commands.
class SimScript {
  public:
    void update(PendulumLink& link, double now_seconds);
    [[nodiscard]] bool is_done() const { return stage_ == Stage::Done; }

  private:
    enum class Stage { WaitingForTelemetry, WaitingForController, Done };

    Stage stage_{Stage::WaitingForTelemetry};
    std::optional<double> controller_sent_seconds_;
};
} // namespace pendulum::gui

#include "core/sim_script.h"

namespace pendulum::gui {
namespace {
// The controller request is repeated when it is not confirmed in this time.
constexpr double kControllerRetrySeconds = 2.0;
} // namespace

void SimScript::update(PendulumLink& link, double now_seconds) {
    if (stage_ == Stage::Done || !link.is_connected()) {
        return;
    }
    if (stage_ == Stage::WaitingForTelemetry) {
        if (!link.command_block_reason(CommandKind::SetController) &&
            link.send_set_controller(ControllerKind::Lqr)) {
            controller_sent_seconds_ = now_seconds;
            stage_ = Stage::WaitingForController;
        }
        return;
    }
    if (link.confirmed_controller() == ControllerKind::Lqr) {
        if (link.send(CommandKind::SwingUp)) {
            stage_ = Stage::Done;
        }
    } else if (controller_sent_seconds_ &&
               now_seconds - *controller_sent_seconds_ >= kControllerRetrySeconds) {
        stage_ = Stage::WaitingForTelemetry;
    }
}
} // namespace pendulum::gui

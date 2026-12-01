#include "core/reconnect_policy.h"

#include "core/simulated_serial_port.h"

namespace pendulum::gui {
namespace {
// Absorbs floating point error when comparing the retry time.
constexpr double kTimeToleranceSeconds = 1e-9;
} // namespace

void ReconnectPolicy::note_user_connected(const std::string& port_name) {
    port_name_ = port_name;
    attempt_count_ = 0;
    is_held_back_by_safety_ = false;
    next_attempt_seconds_.reset();
    state_ = port_name == kSimulationPortName ? State::Idle : State::Connected;
}

void ReconnectPolicy::note_user_disconnected() {
    state_ = State::Idle;
    next_attempt_seconds_.reset();
}

std::optional<std::string> ReconnectPolicy::update(bool is_connected, double now_seconds,
                                                   bool is_reconnect_safe) {
    if (is_connected) {
        if (state_ == State::Reconnecting) {
            state_ = State::Connected; // opened by hand while retrying
        }
        return std::nullopt;
    }
    if (state_ == State::Connected && !is_reconnect_safe) {
        state_ = State::Idle;
        is_held_back_by_safety_ = true;
        return std::nullopt;
    }
    if (state_ == State::Connected) {
        state_ = State::Reconnecting;
        attempt_count_ = 0;
        next_attempt_seconds_ = now_seconds + kRetryIntervalSeconds;
    }
    if (state_ != State::Reconnecting || !next_attempt_seconds_ ||
        now_seconds < *next_attempt_seconds_ - kTimeToleranceSeconds) {
        return std::nullopt;
    }
    next_attempt_seconds_ = now_seconds + kRetryIntervalSeconds;
    return port_name_;
}

void ReconnectPolicy::note_attempt_result(bool is_opened, double now_seconds) {
    if (state_ != State::Reconnecting) {
        return;
    }
    ++attempt_count_;
    if (is_opened) {
        state_ = State::Connected;
        next_attempt_seconds_.reset();
    } else {
        next_attempt_seconds_ = now_seconds + kRetryIntervalSeconds;
    }
}
} // namespace pendulum::gui

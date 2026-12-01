#pragma once
#include <optional>
#include <string>

namespace pendulum::gui {
// Decides when to reopen a real serial port that dropped on its own: every second, until it
// opens, the operator cancels, or the operator connects or disconnects by hand. The built-in
// simulator never reconnects. It only says when and where to retry; it sends nothing.
class ReconnectPolicy {
  public:
    static constexpr double kRetryIntervalSeconds = 1.0;

    // The operator connected a port by hand (also called after a manual connect while retrying).
    void note_user_connected(const std::string& port_name);
    // The operator pressed Disconnect or Cancel: no retries until the next manual connect.
    void note_user_disconnected();

    // Call once per frame with the link's connection state. Returns the port to try opening
    // now, or nullopt; after an attempt, report it with note_attempt_result. When the link
    // drops while is_reconnect_safe is false (an emergency stop is unconfirmed or not released)
    // no retry starts: the operator has to reconnect by hand.
    [[nodiscard]] std::optional<std::string> update(bool is_connected, double now_seconds,
                                                    bool is_reconnect_safe = true);
    void note_attempt_result(bool is_opened, double now_seconds);

    [[nodiscard]] bool is_reconnecting() const { return state_ == State::Reconnecting; }
    // True after a drop that was not retried because of an unconfirmed or unreleased stop.
    [[nodiscard]] bool is_held_back_by_safety() const { return is_held_back_by_safety_; }
    [[nodiscard]] const std::string& port_name() const { return port_name_; }
    [[nodiscard]] int attempt_count() const { return attempt_count_; }

  private:
    enum class State { Idle, Connected, Reconnecting };

    State state_{State::Idle};
    std::string port_name_;
    std::optional<double> next_attempt_seconds_;
    int attempt_count_{0};
    bool is_held_back_by_safety_{false};
};
} // namespace pendulum::gui

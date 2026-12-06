#pragma once
#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "protocol.h"

namespace pendulum::gui {

enum class CommandResult { Sent, Done, NoConfirmation, Failed };

struct CommandFeedback {
    std::string command_name;
    CommandResult result{CommandResult::Sent};
};

// Sends S, C and R and confirms each one from telemetry, as the mobile app does.
// There are no acks on the wire: a command is done when the telemetry shows its effect.
class CommandSession {
  public:
    using Clock = std::chrono::steady_clock;

    static constexpr std::chrono::milliseconds kConfirmationTimeout{1000};
    static constexpr std::chrono::milliseconds kResetRetryPeriod{200};
    static constexpr int kMaximumResetSends = 10;

    explicit CommandSession(std::function<void(std::string_view)> send_line)
        : send_line_{std::move(send_line)} {}

    // Call once per frame with the latest fresh sample (nullopt when telemetry is stale).
    void update(const std::optional<SystemStatus>& telemetry, Clock::time_point now) {
        telemetry_ = telemetry;
        if (!pending_) {
            return;
        }
        if (telemetry_ && pending_->is_confirmed(*telemetry_)) {
            finish(CommandResult::Done);
            return;
        }
        if (pending_->is_reset) {
            if (now - pending_->last_sent_at < kResetRetryPeriod) {
                return;
            }
            if (pending_->send_count >= kMaximumResetSends) {
                finish(CommandResult::Failed);
                return;
            }
            send_line_(kResetCommand);
            pending_->last_sent_at = now;
            ++pending_->send_count;
            return;
        }
        if (now - pending_->last_sent_at >= kConfirmationTimeout) {
            finish(CommandResult::NoConfirmation);
        }
    }

    // Why Start cannot be sent now, or nullptr when it can.
    [[nodiscard]] const char* start_blocked_reason() const {
        if (!telemetry_) {
            return "No telemetry";
        }
        switch (telemetry_->device_state) {
        case DeviceState::Idle:
            return nullptr;
        case DeviceState::Fault:
            return "Fault: press Reset first";
        default:
            return "Already running";
        }
    }

    // Why the controller cannot be changed now, or nullptr when it can.
    [[nodiscard]] const char* controller_blocked_reason() const {
        if (!telemetry_) {
            return "No telemetry";
        }
        if (telemetry_->device_state != DeviceState::Idle) {
            return "The controller can be changed only in idle";
        }
        return nullptr;
    }

    // Reset is never blocked.
    void request_start(Clock::time_point now) {
        if (start_blocked_reason() != nullptr) {
            return;
        }
        begin({"Start", false, [](const SystemStatus& status) {
                   return status.device_state == DeviceState::SwingUp ||
                          status.device_state == DeviceState::Balancing;
               }},
              kStartCommand, now);
    }

    void request_controller(ControllerMode mode, Clock::time_point now) {
        if (controller_blocked_reason() != nullptr) {
            return;
        }
        begin({std::string{controller_mode_name(mode)},
               false,
               [mode](const SystemStatus& status) { return status.controller_mode == mode; }},
              make_controller_command(mode), now);
    }

    void request_reset(Clock::time_point now) {
        begin({"Reset", true,
               [](const SystemStatus& status) { return status.device_state == DeviceState::Idle; }},
              kResetCommand, now);
    }

    [[nodiscard]] const std::optional<CommandFeedback>& feedback() const { return feedback_; }
    [[nodiscard]] bool is_reset_pending() const { return pending_ && pending_->is_reset; }

  private:
    struct PendingCommand {
        std::string name;
        bool is_reset{false};
        std::function<bool(const SystemStatus&)> is_confirmed;
        Clock::time_point last_sent_at{};
        int send_count{0};
    };

    void begin(PendingCommand command, std::string_view line, Clock::time_point now) {
        send_line_(line);
        command.last_sent_at = now;
        command.send_count = 1;
        feedback_ = CommandFeedback{command.name, CommandResult::Sent};
        pending_ = std::move(command);
    }

    void finish(CommandResult result) {
        feedback_ = CommandFeedback{pending_->name, result};
        pending_.reset();
    }

    std::function<void(std::string_view)> send_line_;
    std::optional<SystemStatus> telemetry_;
    std::optional<PendingCommand> pending_;
    std::optional<CommandFeedback> feedback_;
};
} // namespace pendulum::gui

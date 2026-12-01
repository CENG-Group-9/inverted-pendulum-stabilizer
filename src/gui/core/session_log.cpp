#include "core/session_log.h"

#include <utility>

namespace pendulum::gui {
namespace {
// Unacked routine commands remembered at most; older ones are forgotten (their acks log plainly).
constexpr std::size_t kMaximumTrackedCommands = 4096;

bool is_routine_kind(CommandKind kind) {
    return kind == CommandKind::Drive || kind == CommandKind::SetTarget;
}
} // namespace

void SessionLog::on_link_opened(const std::string& source, double) {
    if (source != data_.source) {
        clear();
        data_.source = source;
    }
}

void SessionLog::on_telemetry(const Telemetry& telemetry) {
    if (data_.samples.size() >= kMaximumSamples) {
        is_full_ = true;
        return;
    }
    data_.samples.push_back(telemetry);
}

void SessionLog::on_command_sent(const Command& command, double time_seconds) {
    if (is_routine_kind(command.kind)) {
        if (routine_command_kinds_.size() >= kMaximumTrackedCommands) {
            routine_command_kinds_.clear();
        }
        routine_command_kinds_[command.id] = command.kind;
        add_routine_command(command, time_seconds);
        return;
    }
    streak_.reset();
    add_event(time_seconds, command, true);
}

void SessionLog::on_ack(const Ack& ack, double time_seconds) {
    const auto routine = routine_command_kinds_.find(ack.id);
    if (routine != routine_command_kinds_.end()) {
        const CommandKind kind = routine->second;
        routine_command_kinds_.erase(routine);
        add_routine_ack(ack, kind, time_seconds);
        return;
    }
    streak_.reset();
    add_event(time_seconds, ack, true);
}

void SessionLog::on_mode(PendulumMode mode, double time_seconds) {
    streak_.reset();
    add_event(time_seconds, ModeLine{mode}, true);
}

void SessionLog::on_fault(const std::string& fault_name, double time_seconds) {
    streak_.reset();
    add_event(time_seconds, FaultLine{fault_name}, true);
}

void SessionLog::on_link_closed(double time_seconds) {
    streak_.reset();
    routine_command_kinds_.clear();
    add_event(time_seconds, FaultLine{kLinkClosedFaultName}, true);
}

void SessionLog::clear() {
    data_.samples.clear();
    data_.events.clear();
    streak_.reset();
    routine_command_kinds_.clear();
    is_full_ = false;
}

// First command of a streak is logged as it is; later ones share one slot that is overwritten.
void SessionLog::add_routine_command(const Command& command, double time_seconds) {
    if (!streak_ || streak_->kind != command.kind) {
        Streak new_streak;
        new_streak.kind = command.kind;
        streak_ = new_streak;
        add_event(time_seconds, command, false);
        streak_->has_command = true;
        return;
    }
    if (streak_->last_command_index) {
        data_.events[*streak_->last_command_index] = SessionEvent{time_seconds, command};
        return;
    }
    const std::size_t size_before = data_.events.size();
    add_event(time_seconds, command, false);
    if (data_.events.size() > size_before) {
        streak_->last_command_index = size_before;
    }
}

void SessionLog::add_routine_ack(const Ack& ack, CommandKind kind, double time_seconds) {
    if (!streak_ || streak_->kind != kind) {
        add_event(time_seconds, ack, false); // its streak is over: nothing to merge into
        return;
    }
    if (!streak_->has_ack) {
        streak_->has_ack = true;
        add_event(time_seconds, ack, false);
        return;
    }
    if (streak_->last_ack_index) {
        data_.events[*streak_->last_ack_index] = SessionEvent{time_seconds, ack};
        return;
    }
    const std::size_t size_before = data_.events.size();
    add_event(time_seconds, ack, false);
    if (data_.events.size() > size_before) {
        streak_->last_ack_index = size_before;
    }
}

void SessionLog::add_event(double time_seconds, SessionEventPayload payload, bool is_important) {
    const std::size_t limit = is_important ? kMaximumEvents : kMaximumEvents - kReservedImportantEvents;
    if (data_.events.size() >= limit) {
        is_full_ = true;
        return;
    }
    data_.events.push_back(SessionEvent{time_seconds, std::move(payload)});
}
} // namespace pendulum::gui

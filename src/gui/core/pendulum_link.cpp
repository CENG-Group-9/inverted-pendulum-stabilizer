#include "core/pendulum_link.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <variant>

#include "core/device_line.h"

namespace pendulum::gui {
namespace {
constexpr std::size_t kReadChunkSize = 256;
constexpr std::size_t kMaximumReadsPerPoll = 64;
constexpr double kNoWaitSeconds = 0.0;
// Absorbs floating point error when comparing elapsed times against intervals.
constexpr double kTimeToleranceSeconds = 1e-9;

bool has_elapsed(double now_seconds, double start_seconds, double interval_seconds) {
    return now_seconds - start_seconds >= interval_seconds - kTimeToleranceSeconds;
}
} // namespace

PendulumLink::PendulumLink(std::unique_ptr<ISerialPort> serial_port)
    : serial_port_{std::move(serial_port)} {}

bool PendulumLink::connect(const std::string& device_path) {
    disconnect();
    reset_link_state();
    if (!serial_port_ || !serial_port_->open(device_path)) {
        return false;
    }
    state_ = LinkState::Open;
    return true;
}

void PendulumLink::disconnect() {
    if (serial_port_ && serial_port_->is_open()) {
        serial_port_->close();
    }
    pending_commands_.clear();
    line_splitter_.clear();
    latest_telemetry_.reset(); // a dropped link must not show old data as live
    mode_.reset();
    if (emergency_stop_status_ == EmergencyStopStatus::Sending) {
        finish_emergency_stop_without_ack();
    }
    consecutive_write_failures_ = 0;
    state_ = LinkState::Disconnected;
}

void PendulumLink::reset_link_state() {
    telemetry_history_.clear();
    latest_telemetry_.reset();
    mode_.reset();
    last_fault_.reset();
    confirmed_controller_.reset();
    last_command_result_.reset();
    last_telemetry_seconds_.reset();
    last_heartbeat_seconds_.reset();
    latest_poll_seconds_.reset();
    last_command_id_ = 0;
    consecutive_write_failures_ = 0;
    emergency_stop_status_ = EmergencyStopStatus::None;
    emergency_stop_reason_.clear();
    emergency_command_id_ = 0;
    emergency_attempt_count_ = 0;
    has_emergency_write_succeeded_ = false;
    last_emergency_attempt_seconds_.reset();
    is_release_required_ = false;
}

void PendulumLink::poll(double now_seconds) {
    if (state_ == LinkState::Disconnected) {
        return;
    }
    const std::optional<double> previous_poll_seconds = latest_poll_seconds_;
    latest_poll_seconds_ = now_seconds;
    read_incoming(now_seconds, previous_poll_seconds);
    if (state_ == LinkState::Disconnected) {
        return;
    }
    expire_pending_commands(now_seconds);
    retry_emergency_stop_if_due(now_seconds);
    if (state_ == LinkState::Disconnected) {
        return;
    }
    send_heartbeat_if_due(now_seconds);
    if (state_ != LinkState::Disconnected) {
        update_state(now_seconds);
    }
}

void PendulumLink::read_incoming(double now_seconds,
                                 std::optional<double> previous_poll_seconds) {
    std::array<char, kReadChunkSize> chunk{};
    std::vector<DeviceLine> parsed_lines;
    bool has_port_failed = false;
    for (std::size_t read_count = 0; read_count < kMaximumReadsPerPoll; ++read_count) {
        const std::optional<std::size_t> byte_count = serial_port_->read_some(chunk, kNoWaitSeconds);
        if (!byte_count) {
            has_port_failed = true; // port error or cable unplugged
            break;
        }
        if (*byte_count == 0) {
            break;
        }
        for (const std::string& line :
             line_splitter_.feed(std::string_view{chunk.data(), *byte_count})) {
            if (std::optional<DeviceLine> parsed_line = parse_device_line(line)) {
                parsed_lines.push_back(std::move(*parsed_line));
            }
        }
    }

    // Samples of one poll are spread evenly up to now so they are not stair-stepped.
    std::size_t telemetry_count{0};
    for (const DeviceLine& line : parsed_lines) {
        telemetry_count += std::holds_alternative<Telemetry>(line) ? 1 : 0;
    }
    double spread_start_seconds = now_seconds;
    if (previous_poll_seconds && telemetry_count > 0) {
        spread_start_seconds =
            std::max(*previous_poll_seconds, now_seconds - kMaximumTimestampSpreadSeconds);
        if (last_telemetry_seconds_) {
            spread_start_seconds = std::max(spread_start_seconds, *last_telemetry_seconds_);
        }
        spread_start_seconds = std::min(spread_start_seconds, now_seconds);
    }
    std::size_t telemetry_index{0};
    for (const DeviceLine& line : parsed_lines) {
        if (const auto* telemetry = std::get_if<Telemetry>(&line)) {
            ++telemetry_index;
            const double fraction =
                static_cast<double>(telemetry_index) / static_cast<double>(telemetry_count);
            handle_telemetry(*telemetry,
                             spread_start_seconds + (now_seconds - spread_start_seconds) * fraction);
        } else {
            handle_line(line);
        }
    }
    if (has_port_failed) {
        disconnect();
    }
}

void PendulumLink::handle_telemetry(Telemetry telemetry, double stamp_seconds) {
    telemetry.time_seconds = stamp_seconds;
    latest_telemetry_ = telemetry;
    telemetry_history_.push(telemetry);
    last_telemetry_seconds_ = stamp_seconds;
}

void PendulumLink::handle_line(const DeviceLine& line) {
    if (const auto* ack = std::get_if<Ack>(&line)) {
        handle_ack(*ack);
    } else if (const auto* mode_line = std::get_if<ModeLine>(&line)) {
        mode_ = mode_line->mode;
    } else if (const auto* fault_line = std::get_if<FaultLine>(&line)) {
        last_fault_ = fault_line->name;
    }
}

void PendulumLink::handle_ack(const Ack& ack) {
    if (emergency_stop_status_ == EmergencyStopStatus::Sending && ack.id == emergency_command_id_) {
        emergency_stop_status_ =
            ack.is_accepted ? EmergencyStopStatus::Acknowledged : EmergencyStopStatus::Rejected;
        emergency_stop_reason_ = ack.reason;
        last_command_result_ =
            CommandResult{.id = ack.id,
                          .kind = CommandKind::EmergencyStop,
                          .outcome = ack.is_accepted ? CommandOutcome::Accepted
                                                     : CommandOutcome::Rejected,
                          .reason = ack.reason};
        return;
    }
    const auto pending = std::ranges::find_if(
        pending_commands_, [&ack](const PendingCommand& entry) { return entry.command.id == ack.id; });
    if (pending == pending_commands_.end()) {
        return; // late or unknown ack
    }
    CommandResult result{};
    result.id = ack.id;
    result.kind = pending->command.kind;
    result.outcome = ack.is_accepted ? CommandOutcome::Accepted : CommandOutcome::Rejected;
    result.reason = ack.reason;
    if (ack.is_accepted && pending->command.kind == CommandKind::SetController) {
        confirmed_controller_ = pending->command.controller;
    }
    last_command_result_ = result;
    pending_commands_.erase(pending);
}

void PendulumLink::expire_pending_commands(double now_seconds) {
    for (PendingCommand& pending : pending_commands_) {
        if (!pending.sent_seconds) {
            pending.sent_seconds = now_seconds;
        }
    }
    const auto first_expired = std::ranges::stable_partition(
        pending_commands_, [now_seconds](const PendingCommand& entry) {
            return !has_elapsed(now_seconds, *entry.sent_seconds, kAckTimeoutSeconds);
        });
    for (auto expired = first_expired.begin(); expired != first_expired.end(); ++expired) {
        CommandResult result{};
        result.id = expired->command.id;
        result.kind = expired->command.kind;
        result.outcome = CommandOutcome::TimedOut;
        last_command_result_ = result;
    }
    pending_commands_.erase(first_expired.begin(), first_expired.end());
}

void PendulumLink::send_heartbeat_if_due(double now_seconds) {
    if (last_heartbeat_seconds_ &&
        !has_elapsed(now_seconds, *last_heartbeat_seconds_, kHeartbeatIntervalSeconds)) {
        return;
    }
    // Also stamped on failure so a failing port is retried at the heartbeat pace, not every frame.
    last_heartbeat_seconds_ = now_seconds;
    [[maybe_unused]] const bool is_written = write_line(kHeartbeatLine);
}

void PendulumLink::attempt_emergency_stop_write() {
    ++emergency_attempt_count_;
    const Command command{.id = emergency_command_id_, .kind = CommandKind::EmergencyStop};
    if (write_line(command.encode())) {
        has_emergency_write_succeeded_ = true;
    }
}

void PendulumLink::retry_emergency_stop_if_due(double now_seconds) {
    if (emergency_stop_status_ != EmergencyStopStatus::Sending) {
        return;
    }
    if (!last_emergency_attempt_seconds_) {
        last_emergency_attempt_seconds_ = now_seconds; // the first attempt went out before any poll
        return;
    }
    if (!has_elapsed(now_seconds, *last_emergency_attempt_seconds_,
                     kEmergencyRetryIntervalSeconds)) {
        return;
    }
    if (emergency_attempt_count_ >= kEmergencyMaximumAttempts) {
        finish_emergency_stop_without_ack();
        return;
    }
    last_emergency_attempt_seconds_ = now_seconds;
    attempt_emergency_stop_write();
}

void PendulumLink::finish_emergency_stop_without_ack() {
    emergency_stop_status_ = has_emergency_write_succeeded_ ? EmergencyStopStatus::GaveUp
                                                            : EmergencyStopStatus::WriteFailed;
    last_command_result_ = CommandResult{.id = emergency_command_id_,
                                         .kind = CommandKind::EmergencyStop,
                                         .outcome = CommandOutcome::TimedOut,
                                         .reason = {}};
}

void PendulumLink::update_state(double now_seconds) {
    if (!last_telemetry_seconds_) {
        state_ = LinkState::Open;
    } else if (has_elapsed(now_seconds, *last_telemetry_seconds_, kTelemetryStaleTimeoutSeconds)) {
        state_ = LinkState::Stale;
    } else {
        state_ = LinkState::Receiving;
    }
}

bool PendulumLink::write_line(std::string_view line) {
    if (serial_port_->write_all(line)) {
        consecutive_write_failures_ = 0;
        return true;
    }
    ++consecutive_write_failures_;
    if (consecutive_write_failures_ >= kMaximumConsecutiveWriteFailures) {
        disconnect(); // repeated failed writes mean the port is gone
    }
    return false;
}

std::optional<std::string_view> PendulumLink::command_block_reason(CommandKind kind) const {
    if (state_ == LinkState::Disconnected) {
        return "Not connected";
    }
    if (kind == CommandKind::EmergencyStop) {
        return std::nullopt;
    }
    if (emergency_stop_status_ == EmergencyStopStatus::Sending) {
        return "Emergency stop is being sent";
    }
    if (kind == CommandKind::Idle) {
        return std::nullopt;
    }
    if (is_release_required_) {
        return "Press Idle to release the emergency stop first";
    }
    if (mode_ == PendulumMode::EmergencyStop || mode_ == PendulumMode::Fault) {
        return "Device is stopped or faulted: press Idle first";
    }
    if (state_ == LinkState::Open) {
        return "Waiting for telemetry";
    }
    if (state_ == LinkState::Stale) {
        return "Telemetry is stale";
    }
    return std::nullopt;
}

std::optional<int> PendulumLink::send_command(Command command) {
    if (command_block_reason(command.kind)) {
        return std::nullopt;
    }
    command.id = ++last_command_id_;
    if (!write_line(command.encode())) {
        return std::nullopt;
    }
    if (command.kind == CommandKind::Idle) {
        is_release_required_ = false;
    }
    pending_commands_.push_back(PendingCommand{command, latest_poll_seconds_});
    return command.id;
}

std::optional<int> PendulumLink::send(CommandKind kind) {
    switch (kind) {
    case CommandKind::SwingUp:
    case CommandKind::HoldUpright:
    case CommandKind::Idle:
        return send_command(Command{.kind = kind});
    case CommandKind::EmergencyStop:
        return emergency_stop();
    case CommandKind::SetTarget:
    case CommandKind::Drive:
    case CommandKind::SetController:
        return std::nullopt; // these need a value: use the dedicated send functions
    }
    return std::nullopt;
}

std::optional<int> PendulumLink::send_set_target(double target_cart_position_meters) {
    if (!std::isfinite(target_cart_position_meters)) {
        return std::nullopt;
    }
    return send_command(Command{
        .kind = CommandKind::SetTarget,
        .target_cart_position_meters =
            std::clamp(target_cart_position_meters, -kTargetLimitMeters, kTargetLimitMeters)});
}

std::optional<int> PendulumLink::send_drive(double velocity_meters_per_second) {
    if (!std::isfinite(velocity_meters_per_second)) {
        return std::nullopt;
    }
    return send_command(Command{
        .kind = CommandKind::Drive,
        .drive_velocity_meters_per_second =
            std::clamp(velocity_meters_per_second, -kDriveMaximumSpeedMetersPerSecond,
                       kDriveMaximumSpeedMetersPerSecond)});
}

std::optional<int> PendulumLink::send_set_controller(ControllerKind controller) {
    return send_command(Command{.kind = CommandKind::SetController, .controller = controller});
}

std::optional<int> PendulumLink::emergency_stop() {
    if (state_ == LinkState::Disconnected) {
        return std::nullopt;
    }
    emergency_command_id_ = ++last_command_id_;
    emergency_stop_status_ = EmergencyStopStatus::Sending;
    emergency_stop_reason_.clear();
    emergency_attempt_count_ = 0;
    has_emergency_write_succeeded_ = false;
    last_emergency_attempt_seconds_ = latest_poll_seconds_;
    is_release_required_ = true;
    attempt_emergency_stop_write();
    return emergency_command_id_;
}
} // namespace pendulum::gui

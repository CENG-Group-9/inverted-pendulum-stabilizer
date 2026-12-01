#pragma once
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "core/device_line.h"
#include "core/line_splitter.h"
#include "core/link_observer.h"
#include "core/protocol.h"
#include "core/ring_buffer.h"
#include "core/serial_port.h"

namespace pendulum::gui {
enum class LinkState {
    Disconnected,
    Open, // port open, no telemetry yet
    Receiving,
    Stale, // telemetry was flowing but stopped
};

// State of the latest emergency stop; it survives a dropped link and reconnects until a new stop
// or an acknowledged Idle.
enum class EmergencyStopStatus {
    None,
    Sending, // resent every kEmergencyRetryIntervalSeconds until acked
    Acknowledged,
    Rejected,
    GaveUp, // sent, but no ack after all attempts
    WriteFailed, // no attempt could be written to the port
    NotConnected, // requested while disconnected; sent when the port is connected again
};

enum class CommandOutcome { Accepted, Rejected, TimedOut };

struct CommandResult {
    int id{0};
    CommandKind kind{CommandKind::Idle};
    CommandOutcome outcome{CommandOutcome::TimedOut};
    std::string reason; // the device's reason when rejected
};

// All link logic, driven by explicit calls with the current time so tests need no threads.
class PendulumLink {
  public:
    static constexpr double kHeartbeatIntervalSeconds = 0.2;
    static constexpr double kTelemetryStaleTimeoutSeconds = 0.5;
    static constexpr double kAckTimeoutSeconds = 1.0;
    static constexpr double kHistoryDurationSeconds = 20.0;
    static constexpr double kHistoryMaximumRateHertz = 200.0;
    static constexpr double kEmergencyRetryIntervalSeconds = 0.2;
    static constexpr int kEmergencyMaximumAttempts = 10;
    // A single failed write is tolerated; the port is dropped after this many in a row.
    static constexpr int kMaximumConsecutiveWriteFailures = 3;
    // Telemetry parsed in one poll is spread over at most this long before the poll.
    static constexpr double kMaximumTimestampSpreadSeconds = 0.25;
    static constexpr std::size_t kHistoryCapacity =
        static_cast<std::size_t>(kHistoryDurationSeconds * kHistoryMaximumRateHertz);

    explicit PendulumLink(std::unique_ptr<ISerialPort> serial_port);

    // Opens the port and resets the link state; false when the port cannot be opened. The
    // emergency stop outcome and the release-required latch survive: only an acknowledged Idle
    // or a new stop changes them. An unconfirmed stop (gave up, write failed) is sent again as
    // soon as the port is open. now_seconds stamps events before the first poll.
    [[nodiscard]] bool connect(const std::string& device_path,
                               std::optional<double> now_seconds = std::nullopt);
    void disconnect();

    // Reads and parses incoming bytes, sends the heartbeat, expires pending commands.
    void poll(double now_seconds);

    // Why a command cannot be sent now, or nullopt when it can. Motion commands need fresh
    // telemetry and no unreleased emergency stop (send Idle to release); Idle and
    // EmergencyStop only need an open port.
    [[nodiscard]] std::optional<std::string_view> command_block_reason(CommandKind kind) const;

    // Each returns the command id, or nullopt when blocked (see command_block_reason), the
    // value is not finite, or the write failed.
    [[nodiscard]] std::optional<int> send(CommandKind kind);
    [[nodiscard]] std::optional<int> send_set_target(double target_cart_position_meters);
    [[nodiscard]] std::optional<int> send_drive(double velocity_meters_per_second);
    [[nodiscard]] std::optional<int> send_set_controller(ControllerKind controller);
    // Sent immediately, also when telemetry is stale, then resent until acked or given up.
    // Returns the command id, or nullopt when the port is not open; then the request is latched
    // (status NotConnected, release required) and sent by the next connect().
    [[nodiscard]] std::optional<int> emergency_stop();
    [[nodiscard]] EmergencyStopStatus emergency_stop_status() const {
        return emergency_stop_status_;
    }
    [[nodiscard]] const std::string& emergency_stop_reason() const {
        return emergency_stop_reason_;
    }
    // True from an emergency stop until the device acknowledges Idle; it survives reconnects.
    [[nodiscard]] bool is_release_required() const { return is_release_required_; }
    // False while an emergency stop is unconfirmed or not yet released: reopening a dropped
    // port by itself would hide that, so the operator must reconnect by hand.
    [[nodiscard]] bool is_auto_reconnect_safe() const {
        return emergency_stop_status_ == EmergencyStopStatus::None && !is_release_required_;
    }

    // Observers see telemetry, sent commands, acks, modes, faults and the link closing; they
    // only watch and must outlive the link or be removed first.
    void add_observer(ILinkObserver* observer);
    void remove_observer(ILinkObserver* observer);

    // "simulation" or "serial:<port>" for the port opened last; empty before the first connect.
    [[nodiscard]] const std::string& source() const { return source_; }

    [[nodiscard]] LinkState state() const { return state_; }
    [[nodiscard]] bool is_connected() const { return state_ != LinkState::Disconnected; }
    [[nodiscard]] const std::optional<Telemetry>& latest_telemetry() const {
        return latest_telemetry_;
    }
    [[nodiscard]] const RingBuffer<Telemetry>& telemetry_history() const {
        return telemetry_history_;
    }
    [[nodiscard]] const std::optional<PendulumMode>& mode() const { return mode_; }
    [[nodiscard]] const std::optional<std::string>& last_fault() const { return last_fault_; }
    // Set only after the device accepted a set_controller command.
    [[nodiscard]] const std::optional<ControllerKind>& confirmed_controller() const {
        return confirmed_controller_;
    }
    [[nodiscard]] const std::optional<CommandResult>& last_command_result() const {
        return last_command_result_;
    }
    [[nodiscard]] std::size_t pending_command_count() const { return pending_commands_.size(); }

  private:
    struct PendingCommand {
        Command command;
        std::optional<double> sent_seconds; // unset until the first poll after sending
    };

    [[nodiscard]] std::optional<int> send_command(Command command);
    [[nodiscard]] bool write_line(std::string_view line);
    void read_incoming(double now_seconds, std::optional<double> previous_poll_seconds);
    void handle_telemetry(Telemetry telemetry, double stamp_seconds);
    void handle_line(const DeviceLine& line, double stamp_seconds);
    void handle_ack(const Ack& ack);
    void expire_pending_commands(double now_seconds);
    void send_heartbeat_if_due(double now_seconds);
    void retry_emergency_stop_if_due(double now_seconds);
    void attempt_emergency_stop_write();
    void finish_emergency_stop_without_ack();
    void update_state(double now_seconds);
    void reset_link_state();
    [[nodiscard]] double observer_time_seconds() const {
        return latest_poll_seconds_.value_or(connect_seconds_.value_or(0.0));
    }

    std::unique_ptr<ISerialPort> serial_port_;
    LinkState state_{LinkState::Disconnected};
    LineSplitter line_splitter_;
    RingBuffer<Telemetry> telemetry_history_{kHistoryCapacity};
    std::optional<Telemetry> latest_telemetry_;
    std::optional<PendulumMode> mode_;
    std::optional<std::string> last_fault_;
    std::optional<ControllerKind> confirmed_controller_;
    std::optional<CommandResult> last_command_result_;
    std::vector<PendingCommand> pending_commands_;
    std::vector<ILinkObserver*> observers_;
    std::optional<double> last_telemetry_seconds_;
    std::optional<double> last_heartbeat_seconds_;
    std::optional<double> latest_poll_seconds_;
    std::optional<double> connect_seconds_;
    std::string source_;
    int last_command_id_{0};
    int consecutive_write_failures_{0};
    EmergencyStopStatus emergency_stop_status_{EmergencyStopStatus::None};
    std::string emergency_stop_reason_;
    int emergency_command_id_{0};
    int emergency_attempt_count_{0};
    bool has_emergency_write_succeeded_{false};
    std::optional<double> last_emergency_attempt_seconds_;
    bool is_release_required_{false};
};
} // namespace pendulum::gui

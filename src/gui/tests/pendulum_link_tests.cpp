#include <memory>
#include <string>
#include <vector>

#include "core/pendulum_link.h"
#include "fake_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;
using pendulum::gui::testing::FakeSerialPort;

namespace {
constexpr double kTolerance = 1e-9;
constexpr const char* kPortPath = "COM_TEST";
constexpr const char* kTelemetryLine = "0.1,0.0,0.05,0.0\n";

// Owns a link whose fake port stays observable from the test.
struct LinkFixture {
    LinkFixture() {
        auto fake_port = std::make_unique<FakeSerialPort>();
        port = fake_port.get();
        link = std::make_unique<PendulumLink>(std::move(fake_port));
    }

    FakeSerialPort* port{nullptr}; // observes; the link owns the port
    std::unique_ptr<PendulumLink> link;
};

// Connects and delivers one telemetry sample so the link is Receiving at that time.
void connect_and_receive(LinkFixture& fixture, double now_seconds) {
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.port->queue_incoming(std::string{"mode,idle\n"} + kTelemetryLine);
    fixture.link->poll(now_seconds);
}

void test_connect_failure_and_states() {
    LinkFixture fixture;
    fixture.port->should_fail_open = true;
    PENDULUM_CHECK(!fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.link->state() == LinkState::Disconnected);

    fixture.port->should_fail_open = false;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.port->opened_path == kPortPath);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Open);

    fixture.link->poll(0.0);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Open); // no telemetry yet
    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Receiving);

    fixture.link->disconnect();
    PENDULUM_CHECK(fixture.link->state() == LinkState::Disconnected);
}

void test_telemetry_history_and_modes() {
    LinkFixture fixture;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.port->queue_incoming("0.1,0.0,0.05,0.0\r\n0.2,0.0,0.06,0.0\nmode,stabilize\nfault,motor_stall\n");
    fixture.link->poll(1.0);

    PENDULUM_CHECK(fixture.link->latest_telemetry().has_value());
    PENDULUM_CHECK_NEAR(fixture.link->latest_telemetry()->cart_position_meters, 0.2, kTolerance);
    PENDULUM_CHECK_NEAR(fixture.link->latest_telemetry()->time_seconds, 1.0, kTolerance);
    PENDULUM_CHECK(fixture.link->telemetry_history().size() == 2);
    PENDULUM_CHECK(fixture.link->mode() == PendulumMode::Stabilize);
    PENDULUM_CHECK(fixture.link->last_fault() == "motor_stall");
}

void test_ack_matching() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);

    const std::optional<int> swing_up_id = fixture.link->send(CommandKind::SwingUp);
    const std::optional<int> idle_id = fixture.link->send(CommandKind::Idle);
    PENDULUM_CHECK(swing_up_id == 1);
    PENDULUM_CHECK(idle_id == 2);
    PENDULUM_CHECK(fixture.port->count_written("swing_up,1\n") == 1);
    PENDULUM_CHECK(fixture.link->pending_command_count() == 2);

    fixture.port->queue_incoming("ack,2,0,not allowed, sorry\nack,99,1\n");
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->pending_command_count() == 1); // unknown id 99 ignored
    const auto& rejected = fixture.link->last_command_result();
    PENDULUM_CHECK(rejected.has_value());
    PENDULUM_CHECK(rejected->id == 2);
    PENDULUM_CHECK(rejected->kind == CommandKind::Idle);
    PENDULUM_CHECK(rejected->outcome == CommandOutcome::Rejected);
    PENDULUM_CHECK(rejected->reason == "not allowed, sorry");

    fixture.port->queue_incoming("ack,1,1\n");
    fixture.link->poll(0.2);
    PENDULUM_CHECK(fixture.link->pending_command_count() == 0);
    PENDULUM_CHECK(fixture.link->last_command_result()->outcome == CommandOutcome::Accepted);
}

void test_ack_timeout() {
    LinkFixture fixture;
    connect_and_receive(fixture, 10.0);
    const std::optional<int> command_id = fixture.link->send(CommandKind::HoldUpright);
    PENDULUM_CHECK(command_id.has_value());

    fixture.link->poll(10.0 + PendulumLink::kAckTimeoutSeconds * 0.5);
    PENDULUM_CHECK(fixture.link->pending_command_count() == 1);
    fixture.link->poll(10.0 + PendulumLink::kAckTimeoutSeconds);
    PENDULUM_CHECK(fixture.link->pending_command_count() == 0);
    PENDULUM_CHECK(fixture.link->last_command_result().has_value());
    PENDULUM_CHECK(fixture.link->last_command_result()->id == *command_id);
    PENDULUM_CHECK(fixture.link->last_command_result()->outcome == CommandOutcome::TimedOut);
}

void test_heartbeat_cadence() {
    LinkFixture fixture;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.link->poll(0.0);
    PENDULUM_CHECK(fixture.port->count_written("heartbeat\n") == 1); // first poll sends at once
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.port->count_written("heartbeat\n") == 1);
    fixture.link->poll(0.2);
    PENDULUM_CHECK(fixture.port->count_written("heartbeat\n") == 2);
    fixture.link->poll(0.3);
    fixture.link->poll(0.4);
    PENDULUM_CHECK(fixture.port->count_written("heartbeat\n") == 3);
    fixture.link->poll(0.6); // late poll still sends only one
    PENDULUM_CHECK(fixture.port->count_written("heartbeat\n") == 4);
}

void test_stale_detection_and_recovery() {
    LinkFixture fixture;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(1.0);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Receiving);

    fixture.link->poll(1.0 + PendulumLink::kTelemetryStaleTimeoutSeconds * 0.9);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Receiving);
    fixture.link->poll(1.0 + PendulumLink::kTelemetryStaleTimeoutSeconds);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Stale);
    PENDULUM_CHECK(fixture.link->latest_telemetry().has_value()); // kept for the display

    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(2.0);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Receiving);
}

void test_controller_confirmed_only_after_accepted_ack() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    PENDULUM_CHECK(!fixture.link->confirmed_controller().has_value());

    const std::optional<int> rl_id = fixture.link->send_set_controller(ControllerKind::Rl);
    PENDULUM_CHECK(fixture.port->count_written("set_controller,1,rl\n") == 1);
    PENDULUM_CHECK(!fixture.link->confirmed_controller().has_value()); // sent, not confirmed

    fixture.port->queue_incoming("ack,1,0,rl not loaded\n");
    fixture.link->poll(0.1);
    PENDULUM_CHECK(rl_id == 1);
    PENDULUM_CHECK(!fixture.link->confirmed_controller().has_value()); // rejected

    PENDULUM_CHECK(fixture.link->send_set_controller(ControllerKind::Manual).has_value());
    fixture.port->queue_incoming("ack,2,1\n");
    fixture.link->poll(0.2);
    PENDULUM_CHECK(fixture.link->confirmed_controller() == ControllerKind::Manual);

    PENDULUM_CHECK(fixture.link->send_set_controller(ControllerKind::Lqr).has_value());
    fixture.link->poll(0.2 + PendulumLink::kAckTimeoutSeconds); // timed out, no ack
    PENDULUM_CHECK(fixture.link->confirmed_controller() == ControllerKind::Manual);
}

void test_emergency_stop_while_stale() {
    LinkFixture fixture;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(1.0);
    fixture.link->poll(3.0);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Stale);

    const std::optional<int> stop_id = fixture.link->emergency_stop();
    PENDULUM_CHECK(stop_id.has_value());
    PENDULUM_CHECK(fixture.port->count_written("emergency_stop,1\n") == 1);

    LinkFixture disconnected_fixture;
    PENDULUM_CHECK(!disconnected_fixture.link->emergency_stop().has_value());
}

void test_value_commands_are_limited() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    PENDULUM_CHECK(fixture.link->send_set_target(5.0).has_value());
    PENDULUM_CHECK(fixture.port->count_written("set_target,1,0.3780\n") == 1);
    PENDULUM_CHECK(fixture.link->send_drive(-2.0).has_value());
    PENDULUM_CHECK(fixture.port->count_written("drive,2,-0.3000\n") == 1);

    const std::size_t written_before = fixture.port->written_lines.size();
    PENDULUM_CHECK(!fixture.link->send_set_target(std::nan("")).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(HUGE_VAL).has_value());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SetTarget).has_value());
    PENDULUM_CHECK(fixture.port->written_lines.size() == written_before);
}

void test_read_failure_disconnects_and_clears_data() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    fixture.port->queue_incoming("mode,idle\n");
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->mode() == PendulumMode::Idle);
    fixture.port->should_fail_read = true;
    fixture.link->poll(0.2);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Disconnected);
    PENDULUM_CHECK(!fixture.link->latest_telemetry().has_value());
    PENDULUM_CHECK(!fixture.link->mode().has_value());
}

void test_write_failures_disconnect_only_after_several() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    fixture.port->should_fail_write = true;
    for (int failure_index = 1; failure_index < PendulumLink::kMaximumConsecutiveWriteFailures;
         ++failure_index) {
        PENDULUM_CHECK(!fixture.link->send(CommandKind::Idle).has_value());
        PENDULUM_CHECK(fixture.link->state() != LinkState::Disconnected);
    }
    fixture.port->should_fail_write = false;
    PENDULUM_CHECK(fixture.link->send(CommandKind::Idle).has_value()); // success resets the count
    fixture.port->should_fail_write = true;
    for (int failure_index = 0; failure_index < PendulumLink::kMaximumConsecutiveWriteFailures;
         ++failure_index) {
        PENDULUM_CHECK(!fixture.link->send(CommandKind::Idle).has_value());
    }
    PENDULUM_CHECK(fixture.link->state() == LinkState::Disconnected);
}

void test_heartbeat_write_failure_is_tolerated() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    fixture.port->should_fail_write = true;
    fixture.link->poll(0.2);
    fixture.link->poll(0.21); // not due again yet: the failed attempt still counts as an attempt
    PENDULUM_CHECK(fixture.link->state() != LinkState::Disconnected);
    fixture.port->should_fail_write = false;
    fixture.link->poll(0.4);
    PENDULUM_CHECK(fixture.link->state() != LinkState::Disconnected);
}

void test_emergency_stop_retries_until_ack() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    PENDULUM_CHECK(stop_id.has_value());
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    const std::string stop_line = "emergency_stop," + std::to_string(*stop_id) + "\n";
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 1);

    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 1);
    fixture.link->poll(0.2); // first poll stamped the attempt at 0.0, so a retry is due
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 2);
    fixture.link->poll(0.4);
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 3);

    fixture.port->queue_incoming("ack," + std::to_string(*stop_id) + ",1\n");
    fixture.link->poll(0.5);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Acknowledged);
    fixture.link->poll(0.7);
    fixture.link->poll(0.9);
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 3); // retries stopped
}

void test_emergency_stop_gives_up_after_maximum_attempts() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    const std::string stop_line = "emergency_stop," + std::to_string(*stop_id) + "\n";
    for (int step = 1; step <= PendulumLink::kEmergencyMaximumAttempts + 2; ++step) {
        fixture.link->poll(PendulumLink::kEmergencyRetryIntervalSeconds * step);
        fixture.port->queue_incoming(kTelemetryLine); // keeps the link alive
    }
    PENDULUM_CHECK(fixture.port->count_written(stop_line) ==
                   static_cast<std::size_t>(PendulumLink::kEmergencyMaximumAttempts));
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::GaveUp);
    PENDULUM_CHECK(fixture.link->last_command_result()->outcome == CommandOutcome::TimedOut);
}

void test_emergency_stop_rejection_stops_retries() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    const std::string stop_line = "emergency_stop," + std::to_string(*stop_id) + "\n";
    fixture.port->queue_incoming("ack," + std::to_string(*stop_id) + ",0,motor busy\n");
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Rejected);
    PENDULUM_CHECK(fixture.link->emergency_stop_reason() == "motor busy");
    fixture.link->poll(0.5);
    PENDULUM_CHECK(fixture.port->count_written(stop_line) == 1);
}

void test_emergency_stop_write_failure_is_kept_after_link_drops() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    fixture.port->should_fail_write = true;
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    PENDULUM_CHECK(stop_id.has_value()); // a single failed write does not drop the link
    PENDULUM_CHECK(fixture.link->state() != LinkState::Disconnected);
    fixture.link->poll(0.2);
    fixture.link->poll(0.4);
    PENDULUM_CHECK(fixture.link->state() == LinkState::Disconnected);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::WriteFailed);

    // Kept across a reconnect; the unconfirmed stop is sent again once the port is open.
    fixture.port->should_fail_write = false;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    PENDULUM_CHECK(fixture.link->is_release_required());
}

void test_motion_requires_receiving_telemetry() {
    LinkFixture fixture;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    fixture.link->poll(0.0); // Open: no telemetry yet
    const std::size_t written_before = fixture.port->written_lines.size();
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::HoldUpright).has_value());
    PENDULUM_CHECK(!fixture.link->send_set_target(0.1).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(0.1).has_value());
    PENDULUM_CHECK(!fixture.link->send_set_controller(ControllerKind::Rl).has_value());
    PENDULUM_CHECK(fixture.port->written_lines.size() == written_before);
    PENDULUM_CHECK(fixture.link->command_block_reason(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->command_block_reason(CommandKind::Idle).has_value());
    PENDULUM_CHECK(!fixture.link->command_block_reason(CommandKind::EmergencyStop).has_value());
    PENDULUM_CHECK(fixture.link->send(CommandKind::Idle).has_value());

    PENDULUM_CHECK(fixture.link->command_block_reason(CommandKind::SwingUp).value_or("") ==
                   "Waiting for telemetry");
    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(0.05);
    // Telemetry but no mode line yet: motion stays blocked, Idle and e-stop do not.
    PENDULUM_CHECK(fixture.link->command_block_reason(CommandKind::SwingUp).value_or("") ==
                   "Device mode unknown");
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(0.1).has_value());
    PENDULUM_CHECK(!fixture.link->send_set_controller(ControllerKind::Lqr).has_value());
    PENDULUM_CHECK(!fixture.link->command_block_reason(CommandKind::Idle).has_value());
    fixture.port->queue_incoming(std::string{"mode,idle\n"} + kTelemetryLine);
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->send(CommandKind::SwingUp).has_value());

    fixture.link->poll(0.1 + PendulumLink::kTelemetryStaleTimeoutSeconds + 0.1); // Stale
    PENDULUM_CHECK(fixture.link->state() == LinkState::Stale);
    PENDULUM_CHECK(!fixture.link->send(CommandKind::HoldUpright).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(0.1).has_value());
    PENDULUM_CHECK(fixture.link->send(CommandKind::Idle).has_value());
    PENDULUM_CHECK(fixture.link->emergency_stop().has_value());
}

void test_motion_refused_after_emergency_stop_until_idle() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    PENDULUM_CHECK(stop_id.has_value());
    // While the stop is still being sent even Idle is refused.
    PENDULUM_CHECK(!fixture.link->send(CommandKind::Idle).has_value());
    fixture.port->queue_incoming("ack," + std::to_string(*stop_id) + ",1\n" + kTelemetryLine);
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->is_release_required());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::HoldUpright).has_value());
    PENDULUM_CHECK(!fixture.link->send_set_target(0.1).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(0.1).has_value());
    PENDULUM_CHECK(!fixture.link->send_set_controller(ControllerKind::Lqr).has_value());

    const std::optional<int> idle_id = fixture.link->send(CommandKind::Idle);
    PENDULUM_CHECK(idle_id.has_value());
    // Released only once the device acknowledges Idle.
    PENDULUM_CHECK(fixture.link->is_release_required());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
    fixture.port->queue_incoming("ack," + std::to_string(*idle_id) + ",1\n" + kTelemetryLine);
    fixture.link->poll(0.2);
    PENDULUM_CHECK(!fixture.link->is_release_required());
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::None);
    PENDULUM_CHECK(fixture.link->send(CommandKind::SwingUp).has_value());
}

void test_rejected_idle_keeps_the_latch() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    fixture.port->queue_incoming("ack," + std::to_string(*stop_id) + ",1\n" + kTelemetryLine);
    fixture.link->poll(0.1);
    const std::optional<int> idle_id = fixture.link->send(CommandKind::Idle);
    fixture.port->queue_incoming("ack," + std::to_string(*idle_id) + ",0,busy\n" + kTelemetryLine);
    fixture.link->poll(0.2);
    PENDULUM_CHECK(fixture.link->is_release_required());
}

void test_latch_survives_a_drop_and_reconnect() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> stop_id = fixture.link->emergency_stop();
    fixture.port->queue_incoming("ack," + std::to_string(*stop_id) + ",1\n" + kTelemetryLine);
    fixture.link->poll(0.1);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Acknowledged);

    fixture.port->should_fail_read = true; // cable pulled
    fixture.link->poll(0.2);
    PENDULUM_CHECK(!fixture.link->is_connected());
    PENDULUM_CHECK(!fixture.link->is_auto_reconnect_safe());

    fixture.port->should_fail_read = false;
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Acknowledged);
    PENDULUM_CHECK(fixture.link->is_release_required());
    fixture.port->queue_incoming(kTelemetryLine);
    fixture.link->poll(1.0);
    PENDULUM_CHECK(fixture.link->command_block_reason(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
    PENDULUM_CHECK(!fixture.link->send_drive(0.1).has_value());
    PENDULUM_CHECK(fixture.link->send(CommandKind::Idle).has_value());
}

void test_unconfirmed_stop_is_resent_after_reconnect() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    PENDULUM_CHECK(fixture.link->emergency_stop().has_value()); // never acked
    fixture.port->should_fail_read = true;
    fixture.link->poll(0.1);
    PENDULUM_CHECK(!fixture.link->is_connected());
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::GaveUp);
    PENDULUM_CHECK(!fixture.link->is_auto_reconnect_safe());

    fixture.port->should_fail_read = false;
    fixture.port->written_lines.clear();
    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    // Ids never restart, so the resend has a new id.
    PENDULUM_CHECK(fixture.port->count_written("emergency_stop,2\n") == 1);
    PENDULUM_CHECK(fixture.link->is_release_required());
    fixture.link->poll(1.0);
    fixture.link->poll(1.3); // the normal retry
    PENDULUM_CHECK(fixture.port->count_written("emergency_stop,2\n") >= 2);
    fixture.port->queue_incoming(std::string{"ack,2,1\n"} + kTelemetryLine);
    fixture.link->poll(1.4);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Acknowledged);
}

void test_stale_ack_of_an_earlier_connection_changes_nothing() {
    LinkFixture fixture;
    connect_and_receive(fixture, 0.0);
    const std::optional<int> old_stop_id = fixture.link->emergency_stop();
    PENDULUM_CHECK(old_stop_id.has_value());
    fixture.port->should_fail_read = true;
    fixture.link->poll(0.1);
    fixture.port->should_fail_read = false;
    PENDULUM_CHECK(fixture.link->connect(kPortPath)); // resends the unconfirmed stop
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    PENDULUM_CHECK(fixture.port->count_written("emergency_stop," + std::to_string(*old_stop_id + 1) +
                                               "\n") == 1);
    // A late ack of the old stop arrives: it is not the new one.
    fixture.port->queue_incoming("ack," + std::to_string(*old_stop_id) + ",1\n");
    fixture.link->poll(1.0);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    PENDULUM_CHECK(fixture.link->is_release_required());

    // Same for an Idle: a late ack carrying an old id does not release the latch.
    fixture.port->queue_incoming("ack," + std::to_string(*old_stop_id + 1) + ",1\nmode,idle\n" + kTelemetryLine);
    fixture.link->poll(1.1);
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Acknowledged);
    const std::optional<int> idle_id = fixture.link->send(CommandKind::Idle);
    PENDULUM_CHECK(idle_id.has_value() && *idle_id > *old_stop_id + 1);
    fixture.port->queue_incoming("ack," + std::to_string(*old_stop_id) + ",1\n");
    fixture.link->poll(1.2);
    PENDULUM_CHECK(fixture.link->is_release_required());
    fixture.port->queue_incoming("ack," + std::to_string(*idle_id) + ",1\n");
    fixture.link->poll(1.3);
    PENDULUM_CHECK(!fixture.link->is_release_required());
}

void test_stop_while_disconnected_is_latched_and_sent_on_connect() {
    LinkFixture fixture;
    PENDULUM_CHECK(!fixture.link->emergency_stop().has_value()); // nothing can be sent
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::NotConnected);
    PENDULUM_CHECK(fixture.link->is_release_required());
    PENDULUM_CHECK(!fixture.link->is_auto_reconnect_safe());

    PENDULUM_CHECK(fixture.link->connect(kPortPath));
    PENDULUM_CHECK(fixture.link->emergency_stop_status() == EmergencyStopStatus::Sending);
    PENDULUM_CHECK(fixture.port->count_written("emergency_stop,1\n") == 1);
    PENDULUM_CHECK(fixture.link->is_release_required());
    fixture.port->queue_incoming(std::string{"ack,1,1\nmode,idle\n"} + kTelemetryLine);
    fixture.link->poll(0.1);
    PENDULUM_CHECK(!fixture.link->send(CommandKind::SwingUp).has_value());
}

struct TimeObserver final : ILinkObserver {
    void on_telemetry(const Telemetry&) override {}
    void on_command_sent(const Command&, double time_seconds) override {
        times.push_back(time_seconds);
    }
    void on_ack(const Ack&, double) override {}
    void on_mode(PendulumMode, double) override {}
    void on_fault(const std::string&, double) override {}
    void on_link_closed(double) override {}
    std::vector<double> times;
};

void test_observers_see_the_connect_time_before_the_first_poll() {
    LinkFixture fixture;
    TimeObserver observer;
    fixture.link->add_observer(&observer);
    PENDULUM_CHECK(fixture.link->connect(kPortPath, 100.0));
    PENDULUM_CHECK(fixture.link->emergency_stop().has_value());
    fixture.link->poll(100.5);
    PENDULUM_CHECK(fixture.link->emergency_stop().has_value());
    PENDULUM_CHECK(observer.times.size() == 2);
    PENDULUM_CHECK_NEAR(observer.times[0], 100.0, kTolerance);
    PENDULUM_CHECK(observer.times[1] >= observer.times[0]);
    fixture.link->remove_observer(&observer);
}

void test_timestamps_are_spread_within_a_poll() {
    LinkFixture fixture;
    connect_and_receive(fixture, 1.0);
    fixture.port->queue_incoming("0.1,0,0,0\n0.2,0,0,0\n0.3,0,0,0\n0.4,0,0,0\n");
    fixture.link->poll(1.1);
    const RingBuffer<Telemetry>& history = fixture.link->telemetry_history();
    PENDULUM_CHECK(history.size() == 5);
    PENDULUM_CHECK_NEAR(history.at(1).time_seconds, 1.025, kTolerance);
    PENDULUM_CHECK_NEAR(history.at(2).time_seconds, 1.05, kTolerance);
    PENDULUM_CHECK_NEAR(history.at(3).time_seconds, 1.075, kTolerance);
    PENDULUM_CHECK_NEAR(history.at(4).time_seconds, 1.1, kTolerance);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("connect failure and states", test_connect_failure_and_states);
    run_test("telemetry history and modes", test_telemetry_history_and_modes);
    run_test("ack matching", test_ack_matching);
    run_test("ack timeout", test_ack_timeout);
    run_test("heartbeat cadence", test_heartbeat_cadence);
    run_test("stale detection and recovery", test_stale_detection_and_recovery);
    run_test("controller confirmed only after accepted ack",
             test_controller_confirmed_only_after_accepted_ack);
    run_test("emergency stop while stale", test_emergency_stop_while_stale);
    run_test("value commands are limited", test_value_commands_are_limited);
    run_test("read failure disconnects", test_read_failure_disconnects_and_clears_data);
    run_test("write failures need several", test_write_failures_disconnect_only_after_several);
    run_test("heartbeat write failure", test_heartbeat_write_failure_is_tolerated);
    run_test("e-stop retries until ack", test_emergency_stop_retries_until_ack);
    run_test("e-stop gives up", test_emergency_stop_gives_up_after_maximum_attempts);
    run_test("e-stop rejection", test_emergency_stop_rejection_stops_retries);
    run_test("e-stop write failure kept",
             test_emergency_stop_write_failure_is_kept_after_link_drops);
    run_test("motion needs receiving", test_motion_requires_receiving_telemetry);
    run_test("motion refused until idle", test_motion_refused_after_emergency_stop_until_idle);
    run_test("rejected idle keeps latch", test_rejected_idle_keeps_the_latch);
    run_test("latch survives reconnect", test_latch_survives_a_drop_and_reconnect);
    run_test("unconfirmed stop resent", test_unconfirmed_stop_is_resent_after_reconnect);
    run_test("connect time for observers", test_observers_see_the_connect_time_before_the_first_poll);
    run_test("stale ack ignored", test_stale_ack_of_an_earlier_connection_changes_nothing);
    run_test("stop while disconnected", test_stop_while_disconnected_is_latched_and_sent_on_connect);
    run_test("timestamps spread", test_timestamps_are_spread_within_a_poll);
    return pendulum::gui::testing::finish_tests();
}

#include <string>
#include <variant>

#include "core/session_log.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kTolerance = 1e-9;

std::size_t count_events_of_kind(const SessionData& data, CommandKind kind) {
    std::size_t count{0};
    for (const SessionEvent& event : data.events) {
        const auto* command = std::get_if<Command>(&event.payload);
        count += (command != nullptr && command->kind == kind) ? 1U : 0U;
    }
    return count;
}

std::size_t count_acks(const SessionData& data) {
    std::size_t count{0};
    for (const SessionEvent& event : data.events) {
        count += std::holds_alternative<Ack>(event.payload) ? 1U : 0U;
    }
    return count;
}

// A drive command and its ack, like the 20 Hz traffic of a held key.
void send_drive_and_ack(SessionLog& log, int id, double time_seconds, double velocity) {
    log.on_command_sent(
        Command{.id = id, .kind = CommandKind::Drive, .drive_velocity_meters_per_second = velocity},
        time_seconds);
    log.on_ack(Ack{id, true, {}}, time_seconds + 0.01);
}

void test_drive_streaks_keep_the_first_and_the_latest() {
    SessionLog log;
    for (int id = 1; id <= 200; ++id) {
        send_drive_and_ack(log, id, 0.05 * id, 0.2);
    }
    const SessionData& data = log.data();
    PENDULUM_CHECK(count_events_of_kind(data, CommandKind::Drive) == 2);
    PENDULUM_CHECK(count_acks(data) == 2);
    // The first command is kept as it was and the latest one (and its ack) are the last ones.
    const auto* first = std::get_if<Command>(&data.events.front().payload);
    PENDULUM_CHECK(first != nullptr && first->id == 1);
    bool has_last_command{false};
    bool has_last_ack{false};
    for (const SessionEvent& event : data.events) {
        if (const auto* command = std::get_if<Command>(&event.payload)) {
            has_last_command = has_last_command || command->id == 200;
        }
        if (const auto* ack = std::get_if<Ack>(&event.payload)) {
            has_last_ack = has_last_ack || ack->id == 200;
        }
    }
    PENDULUM_CHECK(has_last_command && has_last_ack);
}

void test_another_event_ends_the_streak() {
    SessionLog log;
    for (int id = 1; id <= 10; ++id) {
        send_drive_and_ack(log, id, 0.05 * id, 0.2);
    }
    log.on_mode(PendulumMode::SwingUp, 1.0);
    for (int id = 11; id <= 20; ++id) {
        send_drive_and_ack(log, id, 1.0 + 0.05 * id, 0.2);
    }
    // Two streaks of drive lines (2 commands each) and the mode line in between.
    PENDULUM_CHECK(count_events_of_kind(log.data(), CommandKind::Drive) == 4);

    // set_target after drive is its own streak.
    log.on_command_sent(Command{.id = 21, .kind = CommandKind::SetTarget,
                                .target_cart_position_meters = 0.1},
                        3.0);
    PENDULUM_CHECK(count_events_of_kind(log.data(), CommandKind::SetTarget) == 1);
}

void test_important_events_are_never_dropped() {
    SessionLog log;
    // Alternate kinds so nothing coalesces, until the routine events are refused.
    for (std::size_t index = 0; index < SessionLog::kMaximumEvents; ++index) {
        log.on_command_sent(Command{.id = static_cast<int>(index),
                                    .kind = index % 2 == 0 ? CommandKind::Drive
                                                           : CommandKind::SetTarget},
                            static_cast<double>(index));
        log.on_mode(PendulumMode::Idle, static_cast<double>(index)); // ends each streak
        if (log.is_full()) {
            break;
        }
    }
    PENDULUM_CHECK(log.is_full());
    const std::size_t routine_limit = SessionLog::kMaximumEvents - SessionLog::kReservedImportantEvents;
    PENDULUM_CHECK(log.data().events.size() <= SessionLog::kMaximumEvents);
    PENDULUM_CHECK(log.data().events.size() >= routine_limit);

    // Routine events are refused now, but modes, faults, e-stop and controller events fit.
    const std::size_t size_before = log.data().events.size();
    log.on_command_sent(Command{.id = 1, .kind = CommandKind::Drive}, 1.0);
    PENDULUM_CHECK(log.data().events.size() == size_before);
    log.on_fault("motor_stall", 2.0);
    log.on_command_sent(Command{.id = 2, .kind = CommandKind::EmergencyStop}, 3.0);
    log.on_command_sent(Command{.id = 3, .kind = CommandKind::SetController,
                                .controller = ControllerKind::Lqr},
                        4.0);
    log.on_ack(Ack{3, true, {}}, 4.1);
    log.on_link_closed(5.0);
    PENDULUM_CHECK(log.data().events.size() == size_before + 5);
}

void test_a_different_source_clears_the_log() {
    SessionLog log;
    PENDULUM_CHECK(log.data().source == kUnknownSource);
    log.on_link_opened(kSimulationSource, 0.0);
    log.on_telemetry(Telemetry{});
    log.on_mode(PendulumMode::Idle, 0.1);
    PENDULUM_CHECK(log.data().source == kSimulationSource);
    PENDULUM_CHECK(log.data().samples.size() == 1);

    // Reconnecting to the same source keeps the data; another source starts a fresh log.
    log.on_link_opened(kSimulationSource, 5.0);
    PENDULUM_CHECK(log.data().samples.size() == 1 && log.data().events.size() == 1);
    log.on_link_opened("serial:COM7", 9.0);
    PENDULUM_CHECK(log.data().samples.empty() && log.data().events.empty());
    PENDULUM_CHECK(log.data().source == "serial:COM7");
    PENDULUM_CHECK_NEAR(0.0, 0.0, kTolerance);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("drive streaks coalesce", test_drive_streaks_keep_the_first_and_the_latest);
    run_test("streak ends", test_another_event_ends_the_streak);
    run_test("important events kept", test_important_events_are_never_dropped);
    run_test("source clears log", test_a_different_source_clears_the_log);
    return pendulum::gui::testing::finish_tests();
}

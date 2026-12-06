#include <cstring>
#include <limits>

#include <unity.h>

#include "communication.h"

using namespace pendulum::firmware;
using namespace pendulum::firmware::protocol;

void setUp() {}
void tearDown() {}

// ---- Satır çözme ----

void test_heartbeat_has_no_id() {
    const WireCommand command{parse_command_line("heartbeat\r\n")};
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Heartbeat), static_cast<int>(command.kind));
    TEST_ASSERT_FALSE(command.has_id);
}

void test_mobile_commands_need_an_id() {
    const WireCommand swing_up{parse_command_line("swing_up,42")};
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::SwingUp), static_cast<int>(swing_up.kind));
    TEST_ASSERT_TRUE(swing_up.has_id);
    TEST_ASSERT_EQUAL_UINT32(42, swing_up.id);
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Unknown), static_cast<int>(parse_command_line("idle").kind));
}

void test_drive_reads_id_and_velocity() {
    const WireCommand command{parse_command_line("drive,7,-0.1500")};
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Drive), static_cast<int>(command.kind));
    TEST_ASSERT_EQUAL_UINT32(7, command.id);
    TEST_ASSERT_FLOAT_WITHIN(1e-6F, -0.15F, command.value);
}

void test_bad_lines_are_unknown() {
    const char* const lines[]{"", "   ", "drive,7", "drive,7,abc", "drive,7,nan", "drive,x,0.1", "swing_up,-1",
                              "swing_up,1,2", "launch,1", "set_target,1,inf", "drive,99999999999,0.1"};
    for (const char* line : lines) {
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(WireCommandKind::Unknown),
                                  static_cast<int>(parse_command_line(line).kind), line);
    }
}

void test_too_long_line_is_unknown() {
    char line[kMaxLineLength + 10]{};
    std::memset(line, 'a', sizeof(line) - 1);
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Unknown), static_cast<int>(parse_command_line(line).kind));
}

void test_pc_gui_controller_selection() {
    const WireCommand command{parse_command_line("C,1")};
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::SelectController), static_cast<int>(command.kind));
    TEST_ASSERT_FLOAT_WITHIN(1e-6F, 1.0F, command.value);
}

void test_terminal_words_with_optional_id() {
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Start), static_cast<int>(parse_command_line("start").kind));
    const WireCommand stop{parse_command_line("stop,9")};
    TEST_ASSERT_EQUAL(static_cast<int>(WireCommandKind::Stop), static_cast<int>(stop.kind));
    TEST_ASSERT_TRUE(stop.has_id);
}

// ---- Komut planı ----

void test_swing_up_and_hold_upright_start() {
    const CommandPlan plan{plan_command(parse_command_line("hold_upright,1"), ControlMode::Disarmed)};
    TEST_ASSERT_EQUAL(1, plan.command_count);
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::Start), static_cast<int>(plan.commands[0]));
}

void test_idle_stops_or_clears_fault() {
    const WireCommand idle{parse_command_line("idle,3")};
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::Stop),
                      static_cast<int>(plan_command(idle, ControlMode::Running).commands[0]));
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::ClearFault),
                      static_cast<int>(plan_command(idle, ControlMode::Faulted).commands[0]));
}

void test_drive_starts_first_when_disarmed() {
    const CommandPlan plan{plan_command(parse_command_line("drive,5,0.2"), ControlMode::Disarmed)};
    TEST_ASSERT_EQUAL(2, plan.command_count);
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::Start), static_cast<int>(plan.commands[0]));
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::JogRight), static_cast<int>(plan.commands[1]));
}

void test_drive_direction_follows_sign() {
    const CommandPlan plan{plan_command(parse_command_line("drive,5,-0.2"), ControlMode::Running)};
    TEST_ASSERT_EQUAL(1, plan.command_count);
    TEST_ASSERT_EQUAL(static_cast<int>(OperatorCommand::JogLeft), static_cast<int>(plan.commands[0]));
}

void test_drive_zero_is_accepted_without_command() {
    const CommandPlan plan{plan_command(parse_command_line("drive,5,0"), ControlMode::Running)};
    TEST_ASSERT_EQUAL(0, plan.command_count);
    TEST_ASSERT_EQUAL(static_cast<int>(ImmediateAck::Accept), static_cast<int>(plan.immediate_ack));
}

void test_drive_is_rejected_while_faulted() {
    const CommandPlan plan{plan_command(parse_command_line("drive,5,0.2"), ControlMode::Faulted)};
    TEST_ASSERT_EQUAL(0, plan.command_count);
    TEST_ASSERT_EQUAL(static_cast<int>(ImmediateAck::Reject), static_cast<int>(plan.immediate_ack));
    TEST_ASSERT_EQUAL_STRING("faulted", plan.reject_reason);
}

void test_set_target_is_rejected() {
    const CommandPlan plan{plan_command(parse_command_line("set_target,2,0.1"), ControlMode::Running)};
    TEST_ASSERT_EQUAL(static_cast<int>(ImmediateAck::Reject), static_cast<int>(plan.immediate_ack));
    TEST_ASSERT_EQUAL_STRING("unsupported", plan.reject_reason);
}

// ---- Ack ----

namespace {

HandledCommand handled(OperatorCommand command, StartRejection rejection, ControlMode mode_after) {
    return HandledCommand{CommandRequest{command, 1, true, CommandSource::Mobile}, rejection, mode_after};
}

} // namespace

void test_start_ack_reports_rejection_reason() {
    const AckResult result{
        evaluate_ack(handled(OperatorCommand::Start, StartRejection::OutsideStartWindow, ControlMode::Disarmed))};
    TEST_ASSERT_FALSE(result.is_accepted);
    TEST_ASSERT_EQUAL_STRING("outside_start_window", result.reason);
}

void test_start_ack_accepted_when_running() {
    TEST_ASSERT_TRUE(
        evaluate_ack(handled(OperatorCommand::Start, StartRejection::None, ControlMode::Running)).is_accepted);
}

void test_start_ack_rejected_when_faulted() {
    const AckResult result{evaluate_ack(handled(OperatorCommand::Start, StartRejection::None, ControlMode::Faulted))};
    TEST_ASSERT_FALSE(result.is_accepted);
    TEST_ASSERT_EQUAL_STRING("faulted", result.reason);
}

void test_clear_fault_ack_depends_on_result() {
    TEST_ASSERT_TRUE(
        evaluate_ack(handled(OperatorCommand::ClearFault, StartRejection::None, ControlMode::Disarmed)).is_accepted);
    TEST_ASSERT_FALSE(
        evaluate_ack(handled(OperatorCommand::ClearFault, StartRejection::None, ControlMode::Faulted)).is_accepted);
}

void test_jog_ack_needs_running() {
    TEST_ASSERT_FALSE(
        evaluate_ack(handled(OperatorCommand::JogRight, StartRejection::None, ControlMode::Disarmed)).is_accepted);
    TEST_ASSERT_TRUE(
        evaluate_ack(handled(OperatorCommand::JogLeft, StartRejection::None, ControlMode::Running)).is_accepted);
}

// ---- Biçimlendirme ----

void test_telemetry_line_is_in_meters() {
    const PlantState state{1000.0F, -4.0F, 0.125F, -1.5F};
    char line[96]{};
    const std::size_t length{format_telemetry_line(state, 0.003175F, line, sizeof(line))};
    TEST_ASSERT_EQUAL_STRING("3.1750,-0.0127,0.1250,-1.5000\n", line);
    TEST_ASSERT_EQUAL(std::strlen(line), length);
}

void test_telemetry_line_skips_invalid_values() {
    const PlantState state{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 0.0F};
    char line[96]{"x"};
    TEST_ASSERT_EQUAL(0, format_telemetry_line(state, 0.003175F, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("", line);
}

void test_too_small_buffer_gives_empty_line() {
    const PlantState state{1.0F, 1.0F, 1.0F, 1.0F};
    char line[8]{};
    TEST_ASSERT_EQUAL(0, format_telemetry_line(state, 1.0F, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("", line);
}

void test_ack_lines() {
    char line[64]{};
    static_cast<void>(format_ack_line(12, AckResult{true, nullptr}, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("ack,12,1\n", line);
    static_cast<void>(format_ack_line(13, AckResult{false, "faulted"}, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("ack,13,0,faulted\n", line);
}

void test_mode_and_fault_lines() {
    char line[64]{};
    static_cast<void>(format_mode_line(ControlMode::Running, true, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("mode,stabilize\n", line);
    static_cast<void>(format_mode_line(ControlMode::Running, false, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("mode,drive\n", line);
    static_cast<void>(format_mode_line(ControlMode::Disarmed, true, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("mode,idle\n", line);
    static_cast<void>(format_fault_line(ControlFault::Safety, SafetyFault::CommandTimeout, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("fault,command_timeout\n", line);
    static_cast<void>(format_fault_line(ControlFault::PendulumFell, SafetyFault::None, line, sizeof(line)));
    TEST_ASSERT_EQUAL_STRING("fault,pendulum_fell\n", line);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_heartbeat_has_no_id);
    RUN_TEST(test_mobile_commands_need_an_id);
    RUN_TEST(test_drive_reads_id_and_velocity);
    RUN_TEST(test_bad_lines_are_unknown);
    RUN_TEST(test_too_long_line_is_unknown);
    RUN_TEST(test_pc_gui_controller_selection);
    RUN_TEST(test_terminal_words_with_optional_id);
    RUN_TEST(test_swing_up_and_hold_upright_start);
    RUN_TEST(test_idle_stops_or_clears_fault);
    RUN_TEST(test_drive_starts_first_when_disarmed);
    RUN_TEST(test_drive_direction_follows_sign);
    RUN_TEST(test_drive_zero_is_accepted_without_command);
    RUN_TEST(test_drive_is_rejected_while_faulted);
    RUN_TEST(test_set_target_is_rejected);
    RUN_TEST(test_start_ack_reports_rejection_reason);
    RUN_TEST(test_start_ack_accepted_when_running);
    RUN_TEST(test_start_ack_rejected_when_faulted);
    RUN_TEST(test_clear_fault_ack_depends_on_result);
    RUN_TEST(test_jog_ack_needs_running);
    RUN_TEST(test_telemetry_line_is_in_meters);
    RUN_TEST(test_telemetry_line_skips_invalid_values);
    RUN_TEST(test_too_small_buffer_gives_empty_line);
    RUN_TEST(test_ack_lines);
    RUN_TEST(test_mode_and_fault_lines);
    return UNITY_END();
}

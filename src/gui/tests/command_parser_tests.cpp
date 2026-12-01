#include "core/command_parser.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
void test_plain_commands_round_trip() {
    for (const CommandKind kind : {CommandKind::SwingUp, CommandKind::HoldUpright, CommandKind::Idle,
                                   CommandKind::EmergencyStop}) {
        const Command command{.id = 42, .kind = kind};
        const std::optional<Command> parsed = parse_command_line(command.encode());
        PENDULUM_CHECK(parsed.has_value());
        PENDULUM_CHECK(parsed->kind == kind);
        PENDULUM_CHECK(parsed->id == 42);
    }
}

void test_value_commands_round_trip() {
    const Command target{.id = 3, .kind = CommandKind::SetTarget, .target_cart_position_meters = -0.25};
    const std::optional<Command> parsed_target = parse_command_line(target.encode());
    PENDULUM_CHECK(parsed_target.has_value());
    PENDULUM_CHECK(parsed_target->kind == CommandKind::SetTarget);
    PENDULUM_CHECK_NEAR(parsed_target->target_cart_position_meters, -0.25, 1e-9);

    const Command drive{.id = 4, .kind = CommandKind::Drive, .drive_velocity_meters_per_second = 0.1};
    const std::optional<Command> parsed_drive = parse_command_line(drive.encode());
    PENDULUM_CHECK(parsed_drive.has_value());
    PENDULUM_CHECK_NEAR(parsed_drive->drive_velocity_meters_per_second, 0.1, 1e-9);

    for (const ControllerKind controller :
         {ControllerKind::Lqr, ControllerKind::Rl, ControllerKind::Manual}) {
        const Command select{.id = 5, .kind = CommandKind::SetController, .controller = controller};
        const std::optional<Command> parsed = parse_command_line(select.encode());
        PENDULUM_CHECK(parsed.has_value());
        PENDULUM_CHECK(parsed->controller == controller);
    }
}

void test_malformed_lines_are_rejected() {
    PENDULUM_CHECK(!parse_command_line("").has_value());
    PENDULUM_CHECK(!parse_command_line("swing_up").has_value()); // no id
    PENDULUM_CHECK(!parse_command_line("swing_up,x").has_value());
    PENDULUM_CHECK(!parse_command_line("swing_up,1,2").has_value()); // extra field
    PENDULUM_CHECK(!parse_command_line("jump,1").has_value());
    PENDULUM_CHECK(!parse_command_line("set_target,1").has_value()); // missing value
    PENDULUM_CHECK(!parse_command_line("set_target,1,abc").has_value());
    PENDULUM_CHECK(!parse_command_line("set_target,1,nan").has_value());
    PENDULUM_CHECK(!parse_command_line("drive,1,inf").has_value());
    PENDULUM_CHECK(!parse_command_line("set_controller,1,fuzzy").has_value());
    PENDULUM_CHECK(!parse_command_line("set_controller,1").has_value());
    PENDULUM_CHECK(!parse_command_line("0.1,0.2,0.3,0.4").has_value());
}

void test_heartbeat_line() {
    PENDULUM_CHECK(is_heartbeat_line("heartbeat\n"));
    PENDULUM_CHECK(is_heartbeat_line("heartbeat"));
    PENDULUM_CHECK(!is_heartbeat_line("heartbeat,1"));
    PENDULUM_CHECK(!is_heartbeat_line("idle,1"));
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("plain commands", test_plain_commands_round_trip);
    run_test("value commands", test_value_commands_round_trip);
    run_test("malformed lines", test_malformed_lines_are_rejected);
    run_test("heartbeat", test_heartbeat_line);
    return pendulum::gui::testing::finish_tests();
}

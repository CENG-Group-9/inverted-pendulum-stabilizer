#include <limits>

#include <unity.h>

#include "controllers/jog_controller.h"

using pendulum::firmware::JogConfig;
using pendulum::firmware::JogController;
using pendulum::firmware::OperatorCommand;
using pendulum::firmware::PlantState;

namespace {

constexpr JogConfig kConfig{0.20F, 1.00F, 0.10F, 8.0F, 4.0F};
constexpr float kTolerance{1e-4F};

PlantState at_position(float position_radians) {
    return PlantState{position_radians, 0.0F, 0.0F, 0.0F};
}

} // namespace

void setUp() {}
void tearDown() {}

void test_is_stopped_until_a_direction_is_chosen() {
    JogController controller{kConfig};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_right_moves_positive_at_minimum_speed() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_left_moves_negative() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogLeft);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_speed_up_steps_to_maximum_and_stops_there() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    for (int press_index{0}; press_index < 20; ++press_index) {
        controller.on_operator_command(OperatorCommand::SpeedUp);
    }
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 1.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_speed_down_never_goes_below_minimum() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.on_operator_command(OperatorCommand::SpeedUp);
    controller.on_operator_command(OperatorCommand::SpeedDown);
    controller.on_operator_command(OperatorCommand::SpeedDown);
    controller.on_operator_command(OperatorCommand::SpeedDown);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_speed_changes_in_ten_percent_steps() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::SpeedUp);
    controller.on_operator_command(OperatorCommand::SpeedUp);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.40F, controller.duty_ratio());
}

void test_speed_tapers_linearly_near_the_limit() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    for (int press_index{0}; press_index < 20; ++press_index) {
        controller.on_operator_command(OperatorCommand::SpeedUp);
    }
    // Sınıra 2 rad kala taper bölgesinin yarısı: hız yarıya iner
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.5F, controller.compute_duty_ratio(at_position(6.0F)));
}

void test_stops_at_limit_and_beyond() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(8.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(9.5F)));
}

void test_can_move_back_from_the_limit() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(8.0F)));
    controller.on_operator_command(OperatorCommand::JogLeft);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.20F, controller.compute_duty_ratio(at_position(8.0F)));
}

void test_negative_limit_is_symmetric() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogLeft);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(-8.0F)));
}

void test_reset_stops_and_restores_minimum_speed() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.on_operator_command(OperatorCommand::SpeedUp);
    controller.reset();
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.duty_ratio());
}

void test_non_finite_position_stops_motor() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F,
                             controller.compute_duty_ratio(at_position(std::numeric_limits<float>::quiet_NaN())));
}

void test_invalid_config_means_no_motion() {
    JogController controller{JogConfig{0.20F, 1.0F, 0.1F, 0.0F, 4.0F}};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_motor_stops_when_direction_command_stops_arriving() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.3F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
    controller.advance_time(0.4F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_repeated_direction_commands_keep_the_motor_going() {
    JogController controller{kConfig};
    for (int repeat_index{0}; repeat_index < 50; ++repeat_index) {
        controller.on_operator_command(OperatorCommand::JogRight);
        controller.advance_time(0.1F);
    }
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_direction_can_restart_after_release() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(1.0F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
    controller.on_operator_command(OperatorCommand::JogLeft);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_invalid_elapsed_time_does_not_stop_the_motor() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(-5.0F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_unlimited_mode_does_not_stop_at_any_position() {
    JogController controller{JogConfig{0.20F, 1.0F, 0.1F, 8.0F, 4.0F, 0.6F, false}};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(8.0F)));
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(1000.0F)));
    controller.on_operator_command(OperatorCommand::JogLeft);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.20F, controller.compute_duty_ratio(at_position(-1000.0F)));
}

void test_unlimited_mode_still_stops_without_key_repeat() {
    JogController controller{JogConfig{0.20F, 1.0F, 0.1F, 8.0F, 4.0F, 0.6F, false}};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.7F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_unlimited_mode_still_stops_on_invalid_position() {
    JogController controller{JogConfig{0.20F, 1.0F, 0.1F, 8.0F, 4.0F, 0.6F, false}};
    controller.on_operator_command(OperatorCommand::JogRight);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F,
                             controller.compute_duty_ratio(at_position(std::numeric_limits<float>::quiet_NaN())));
}

void test_unrelated_commands_are_ignored() {
    JogController controller{kConfig};
    controller.on_operator_command(OperatorCommand::Heartbeat);
    controller.on_operator_command(OperatorCommand::Stop);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

namespace {

// Tuş tekrarı akarken 0.3 sn, ilk basıştan sonra 0.6 sn bekler
constexpr JogConfig kKeyRepeatConfig{0.20F, 1.00F, 0.10F, 8.0F, 4.0F, 0.3F, true, 0.6F};

} // namespace

void test_first_press_keeps_the_motor_going_until_key_repeat_starts() {
    JogController controller{kKeyRepeatConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.5F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_single_tap_stops_after_the_first_press_timeout() {
    JogController controller{kKeyRepeatConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.5F);
    controller.advance_time(0.2F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_motor_stops_quickly_after_key_repeat_stops() {
    JogController controller{kKeyRepeatConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.5F);
    // İkinci komut tuşun basılı tutulduğunu gösterir; artık kısa zaman aşımı geçerlidir
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.2F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
    controller.advance_time(0.15F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_opposite_direction_counts_as_a_new_press() {
    JogController controller{kKeyRepeatConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.2F);
    controller.on_operator_command(OperatorCommand::JogLeft);
    controller.advance_time(0.4F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_press_after_release_gets_the_first_press_timeout_again() {
    JogController controller{kKeyRepeatConfig};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(1.0F);
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.5F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

void test_first_press_timeout_is_never_shorter_than_the_repeat_timeout() {
    JogController controller{JogConfig{0.20F, 1.00F, 0.10F, 8.0F, 4.0F, 0.5F, true, 0.1F}};
    controller.on_operator_command(OperatorCommand::JogRight);
    controller.advance_time(0.4F);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.20F, controller.compute_duty_ratio(at_position(0.0F)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_is_stopped_until_a_direction_is_chosen);
    RUN_TEST(test_right_moves_positive_at_minimum_speed);
    RUN_TEST(test_left_moves_negative);
    RUN_TEST(test_speed_up_steps_to_maximum_and_stops_there);
    RUN_TEST(test_speed_down_never_goes_below_minimum);
    RUN_TEST(test_speed_changes_in_ten_percent_steps);
    RUN_TEST(test_speed_tapers_linearly_near_the_limit);
    RUN_TEST(test_stops_at_limit_and_beyond);
    RUN_TEST(test_can_move_back_from_the_limit);
    RUN_TEST(test_negative_limit_is_symmetric);
    RUN_TEST(test_reset_stops_and_restores_minimum_speed);
    RUN_TEST(test_non_finite_position_stops_motor);
    RUN_TEST(test_invalid_config_means_no_motion);
    RUN_TEST(test_motor_stops_when_direction_command_stops_arriving);
    RUN_TEST(test_repeated_direction_commands_keep_the_motor_going);
    RUN_TEST(test_direction_can_restart_after_release);
    RUN_TEST(test_invalid_elapsed_time_does_not_stop_the_motor);
    RUN_TEST(test_unlimited_mode_does_not_stop_at_any_position);
    RUN_TEST(test_unlimited_mode_still_stops_without_key_repeat);
    RUN_TEST(test_unlimited_mode_still_stops_on_invalid_position);
    RUN_TEST(test_unrelated_commands_are_ignored);
    RUN_TEST(test_first_press_keeps_the_motor_going_until_key_repeat_starts);
    RUN_TEST(test_single_tap_stops_after_the_first_press_timeout);
    RUN_TEST(test_motor_stops_quickly_after_key_repeat_stops);
    RUN_TEST(test_opposite_direction_counts_as_a_new_press);
    RUN_TEST(test_press_after_release_gets_the_first_press_timeout_again);
    RUN_TEST(test_first_press_timeout_is_never_shorter_than_the_repeat_timeout);
    return UNITY_END();
}

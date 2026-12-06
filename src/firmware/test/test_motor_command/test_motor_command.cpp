#include <cmath>
#include <limits>

#include <unity.h>

#include "motor_command.h"

using pendulum::firmware::MotorCommand;
using pendulum::firmware::MotorCommandGate;

namespace {

constexpr float kTimeoutSeconds{0.015F};
constexpr float kPeriodSeconds{0.005F};
constexpr float kTolerance{1e-6F};

} // namespace

void setUp() {}
void tearDown() {}

void test_motor_is_off_before_first_sample() {
    MotorCommandGate gate{kTimeoutSeconds};
    TEST_ASSERT_TRUE(gate.has_timed_out());
    const MotorCommand command{gate.on_elapsed(kPeriodSeconds)};
    TEST_ASSERT_FALSE(command.is_enabled);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, command.target_duty_ratio);
}

void test_sample_passes_command_through() {
    MotorCommandGate gate{kTimeoutSeconds};
    const MotorCommand command{gate.on_sample(true, 0.3F)};
    TEST_ASSERT_TRUE(command.is_enabled);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.3F, command.target_duty_ratio);
    TEST_ASSERT_FALSE(gate.has_timed_out());
}

void test_disabled_sample_turns_motor_off_even_with_duty() {
    MotorCommandGate gate{kTimeoutSeconds};
    const MotorCommand command{gate.on_sample(false, 0.8F)};
    TEST_ASSERT_FALSE(command.is_enabled);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, command.target_duty_ratio);
}

void test_invalid_duty_turns_motor_off() {
    MotorCommandGate gate{kTimeoutSeconds};
    TEST_ASSERT_FALSE(gate.on_sample(true, std::numeric_limits<float>::quiet_NaN()).is_enabled);
    TEST_ASSERT_FALSE(gate.on_sample(true, std::numeric_limits<float>::infinity()).is_enabled);
}

void test_last_command_is_held_within_timeout() {
    MotorCommandGate gate{kTimeoutSeconds};
    static_cast<void>(gate.on_sample(true, -0.4F));
    const MotorCommand command{gate.on_elapsed(kPeriodSeconds * 2.0F)};
    TEST_ASSERT_TRUE(command.is_enabled);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -0.4F, command.target_duty_ratio);
}

void test_silence_longer_than_timeout_turns_motor_off() {
    MotorCommandGate gate{kTimeoutSeconds};
    static_cast<void>(gate.on_sample(true, 0.5F));
    static_cast<void>(gate.on_elapsed(kPeriodSeconds * 2.0F));
    const MotorCommand command{gate.on_elapsed(kPeriodSeconds * 2.0F)};
    TEST_ASSERT_FALSE(command.is_enabled);
    TEST_ASSERT_TRUE(gate.has_timed_out());
}

void test_new_sample_after_timeout_recovers() {
    MotorCommandGate gate{kTimeoutSeconds};
    static_cast<void>(gate.on_sample(true, 0.5F));
    static_cast<void>(gate.on_elapsed(1.0F));
    TEST_ASSERT_TRUE(gate.has_timed_out());
    const MotorCommand command{gate.on_sample(true, 0.2F)};
    TEST_ASSERT_TRUE(command.is_enabled);
    TEST_ASSERT_FALSE(gate.has_timed_out());
}

void test_invalid_elapsed_time_is_ignored() {
    MotorCommandGate gate{kTimeoutSeconds};
    static_cast<void>(gate.on_sample(true, 0.5F));
    static_cast<void>(gate.on_elapsed(std::numeric_limits<float>::quiet_NaN()));
    static_cast<void>(gate.on_elapsed(-1.0F));
    TEST_ASSERT_TRUE(gate.on_elapsed(0.0F).is_enabled);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_motor_is_off_before_first_sample);
    RUN_TEST(test_sample_passes_command_through);
    RUN_TEST(test_disabled_sample_turns_motor_off_even_with_duty);
    RUN_TEST(test_invalid_duty_turns_motor_off);
    RUN_TEST(test_last_command_is_held_within_timeout);
    RUN_TEST(test_silence_longer_than_timeout_turns_motor_off);
    RUN_TEST(test_new_sample_after_timeout_recovers);
    RUN_TEST(test_invalid_elapsed_time_is_ignored);
    return UNITY_END();
}

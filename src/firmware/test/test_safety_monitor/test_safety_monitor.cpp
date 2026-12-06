#include <limits>

#include <unity.h>

#include "core/safety_monitor.h"

using pendulum::firmware::SafetyFault;
using pendulum::firmware::SafetyInput;
using pendulum::firmware::SafetyLimits;
using pendulum::firmware::SafetyMonitor;

namespace {

constexpr SafetyLimits kLimits{10.0F, 50.0F, 0.15F, 0.5F, 1.0F, 0.5F};
constexpr SafetyInput kHealthyInput{1.0F, 5.0F, 0.2F};
constexpr float kTick{0.01F};

} // namespace

void setUp() {}
void tearDown() {}

void test_healthy_input_has_no_fault() {
    SafetyMonitor monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(kHealthyInput, kTick));
}

void test_position_limit_trips_in_both_directions() {
    SafetyMonitor positive_monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, positive_monitor.evaluate(SafetyInput{10.5F, 5.0F, 0.2F}, kTick));
    SafetyMonitor negative_monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, negative_monitor.evaluate(SafetyInput{-10.5F, -5.0F, 0.2F}, kTick));
}

void test_overspeed_trips() {
    SafetyMonitor monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::Overspeed, monitor.evaluate(SafetyInput{1.0F, -60.0F, 0.2F}, kTick));
}

void test_nan_measurement_trips() {
    SafetyMonitor monitor{kLimits};
    const float not_a_number{std::numeric_limits<float>::quiet_NaN()};
    TEST_ASSERT_EQUAL(SafetyFault::InvalidMeasurement, monitor.evaluate(SafetyInput{not_a_number, 0.0F, 0.0F}, kTick));
}

void test_stall_trips_only_after_timeout() {
    SafetyMonitor monitor{kLimits};
    const SafetyInput stalled_input{1.0F, 0.0F, 0.25F};
    for (int tick_index{0}; tick_index < 90; ++tick_index) {
        monitor.feed_command_watchdog();
        TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(stalled_input, kTick));
    }
    SafetyFault fault{SafetyFault::None};
    for (int tick_index{0}; tick_index < 20; ++tick_index) {
        monitor.feed_command_watchdog();
        fault = monitor.evaluate(stalled_input, kTick);
    }
    TEST_ASSERT_EQUAL(SafetyFault::StallOrEncoderFailure, fault);
}

void test_low_duty_standing_still_is_not_a_stall() {
    SafetyMonitor monitor{kLimits};
    for (int tick_index{0}; tick_index < 500; ++tick_index) {
        monitor.feed_command_watchdog();
        TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(SafetyInput{1.0F, 0.0F, 0.05F}, kTick));
    }
}

void test_motion_resets_stall_timer() {
    SafetyMonitor monitor{kLimits};
    for (int round_index{0}; round_index < 5; ++round_index) {
        for (int tick_index{0}; tick_index < 80; ++tick_index) {
            monitor.feed_command_watchdog();
            TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(SafetyInput{1.0F, 0.0F, 0.25F}, kTick));
        }
        monitor.feed_command_watchdog();
        TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(SafetyInput{1.0F, 5.0F, 0.25F}, kTick));
    }
}

void test_command_timeout_trips_without_feeding() {
    SafetyMonitor monitor{kLimits};
    SafetyFault fault{SafetyFault::None};
    for (int tick_index{0}; tick_index < 60; ++tick_index) {
        fault = monitor.evaluate(kHealthyInput, kTick);
    }
    TEST_ASSERT_EQUAL(SafetyFault::CommandTimeout, fault);
}

void test_encoder_count_loss_trips() {
    SafetyMonitor monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::EncoderCountLoss, monitor.evaluate(SafetyInput{1.0F, 5.0F, 0.2F, 5}, kTick));
}

void test_small_index_error_is_tolerated() {
    SafetyMonitor monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(SafetyInput{1.0F, 5.0F, 0.2F, -2}, kTick));
}

void test_infinite_position_limit_never_trips_on_position() {
    const SafetyLimits unlimited{std::numeric_limits<float>::infinity(), 50.0F, 0.15F, 0.5F, 1.0F, 0.5F};
    SafetyMonitor monitor{unlimited};
    TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(SafetyInput{1.0e6F, 5.0F, 0.2F}, kTick));
}

void test_fault_is_latched_until_reset() {
    SafetyMonitor monitor{kLimits};
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, monitor.evaluate(SafetyInput{99.0F, 0.0F, 0.0F}, kTick));
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, monitor.evaluate(kHealthyInput, kTick));
    TEST_ASSERT_TRUE(monitor.has_fault());
    monitor.reset();
    TEST_ASSERT_FALSE(monitor.has_fault());
    TEST_ASSERT_EQUAL(SafetyFault::None, monitor.evaluate(kHealthyInput, kTick));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_healthy_input_has_no_fault);
    RUN_TEST(test_position_limit_trips_in_both_directions);
    RUN_TEST(test_overspeed_trips);
    RUN_TEST(test_nan_measurement_trips);
    RUN_TEST(test_stall_trips_only_after_timeout);
    RUN_TEST(test_low_duty_standing_still_is_not_a_stall);
    RUN_TEST(test_motion_resets_stall_timer);
    RUN_TEST(test_command_timeout_trips_without_feeding);
    RUN_TEST(test_encoder_count_loss_trips);
    RUN_TEST(test_small_index_error_is_tolerated);
    RUN_TEST(test_infinite_position_limit_never_trips_on_position);
    RUN_TEST(test_fault_is_latched_until_reset);
    return UNITY_END();
}

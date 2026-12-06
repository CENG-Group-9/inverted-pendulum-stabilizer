#include <cmath>
#include <numbers>

#include <unity.h>

#include "core/pendulum_angle_tracker.h"

using pendulum::firmware::IndexReading;
using pendulum::firmware::PendulumAngleTracker;
using pendulum::firmware::PendulumState;

namespace {

constexpr std::int32_t kCountsPerRevolution{2400};
constexpr float kTolerance{1e-3F};
constexpr float kPi{std::numbers::pi_v<float>};
constexpr float kTick{0.01F};
constexpr IndexReading kNoIndex{0U, 0};

// Aday Z sayım 100'de, onaylayan Z tam tur sonra gelir; açı artık bilinir
void confirm_index(PendulumAngleTracker& tracker) {
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    static_cast<void>(tracker.update(100, IndexReading{1U, 100}, kTick));
    static_cast<void>(tracker.update(100 + kCountsPerRevolution, IndexReading{2U, 100 + kCountsPerRevolution}, kTick));
}

constexpr std::int32_t kConfirmedReference{100 + kCountsPerRevolution};

} // namespace

void setUp() {}
void tearDown() {}

void test_angle_is_unknown_until_first_index() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    const auto state{tracker.update(500, kNoIndex, kTick)};
    TEST_ASSERT_FALSE(state.is_angle_known);
}

void test_single_index_is_not_enough() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    const auto state{tracker.update(100, IndexReading{1U, 100}, kTick)};
    TEST_ASSERT_FALSE(state.is_angle_known);
}

void test_second_index_one_revolution_later_confirms_angle() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.5F};
    confirm_index(tracker);
    const auto state{tracker.update(kConfirmedReference, IndexReading{2U, kConfirmedReference}, kTick)};
    TEST_ASSERT_TRUE(state.is_angle_known);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.5F, state.angle_radians);
}

void test_glitch_burst_near_first_index_never_confirms() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    // Açılışta gürültüden gelen yakın Z darbeleri
    PendulumState state{};
    for (std::uint32_t event_index{1}; event_index <= 60; ++event_index) {
        state = tracker.update(static_cast<std::int32_t>(event_index % 3), IndexReading{event_index, static_cast<std::int32_t>(event_index % 3)}, kTick);
    }
    TEST_ASSERT_FALSE(state.is_angle_known);
}

void test_bogus_first_candidate_is_replaced_by_real_index() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    static_cast<void>(tracker.update(0, IndexReading{1U, 0}, kTick));
    // Gerçek Z uzakta geldi ama ilk aday gürültüydü; sapma büyük, onaylanmaz ama yeni aday olur
    auto state{tracker.update(1500, IndexReading{2U, 1500}, kTick)};
    TEST_ASSERT_FALSE(state.is_angle_known);
    state = tracker.update(1500 + kCountsPerRevolution, IndexReading{3U, 1500 + kCountsPerRevolution}, kTick);
    TEST_ASSERT_TRUE(state.is_angle_known);
}

void test_quarter_turn_after_index_adds_half_pi() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    const auto state{tracker.update(kConfirmedReference + kCountsPerRevolution / 4,
                                    IndexReading{2U, kConfirmedReference}, kTick)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, kPi / 2.0F, state.angle_radians);
}

void test_angle_wraps_into_minus_pi_to_pi() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    const auto state{tracker.update(kConfirmedReference + kCountsPerRevolution * 3 / 4,
                                    IndexReading{2U, kConfirmedReference}, kTick)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -kPi / 2.0F, state.angle_radians);
}

void test_negative_direction_sign_reverses_angle() {
    PendulumAngleTracker tracker{kCountsPerRevolution, -1, 0.0F};
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    static_cast<void>(tracker.update(0, IndexReading{1U, 0}, kTick));
    static_cast<void>(tracker.update(kCountsPerRevolution, IndexReading{2U, kCountsPerRevolution}, kTick));
    const auto state{tracker.update(kCountsPerRevolution + kCountsPerRevolution / 4,
                                    IndexReading{2U, kCountsPerRevolution}, kTick)};
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, -kPi / 2.0F, state.angle_radians);
}

void test_exact_revolution_between_indexes_has_zero_error() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    const std::int32_t next{kConfirmedReference + kCountsPerRevolution};
    const auto state{tracker.update(next, IndexReading{3U, next}, kTick)};
    TEST_ASSERT_EQUAL_INT32(0, state.index_error_counts);
}

void test_lost_counts_are_reported_and_angle_resyncs() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    // Bir turda 3 sayım eksik geldi
    const std::int32_t short_count{kConfirmedReference + kCountsPerRevolution - 3};
    const auto state{tracker.update(short_count, IndexReading{3U, short_count}, kTick)};
    TEST_ASSERT_EQUAL_INT32(-3, state.index_error_counts);
    TEST_ASSERT_FLOAT_WITHIN(kTolerance, 0.0F, state.angle_radians);
}

void test_reverse_revolution_has_zero_error() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    const std::int32_t previous{kConfirmedReference - kCountsPerRevolution};
    const auto state{tracker.update(previous, IndexReading{3U, previous}, kTick)};
    TEST_ASSERT_EQUAL_INT32(0, state.index_error_counts);
}

void test_close_index_after_confirmation_is_ignored_as_glitch() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    confirm_index(tracker);
    const auto state{tracker.update(kConfirmedReference + 10, IndexReading{3U, kConfirmedReference + 10}, kTick)};
    TEST_ASSERT_TRUE(state.is_angle_known);
    TEST_ASSERT_EQUAL_INT32(0, state.index_error_counts);
}

void test_speed_is_reported_before_angle_is_known() {
    PendulumAngleTracker tracker{kCountsPerRevolution, 1, 0.0F};
    static_cast<void>(tracker.update(0, kNoIndex, kTick));
    float speed{0.0F};
    for (int step_index{1}; step_index <= 100; ++step_index) {
        speed = tracker.update(24 * step_index, kNoIndex, kTick).speed_radians_per_second;
    }
    // 24 sayım / 10 ms = 0.01 tur / 10 ms = 2pi rad/s
    TEST_ASSERT_FLOAT_WITHIN(0.1F, 2.0F * kPi, speed);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_angle_is_unknown_until_first_index);
    RUN_TEST(test_single_index_is_not_enough);
    RUN_TEST(test_second_index_one_revolution_later_confirms_angle);
    RUN_TEST(test_glitch_burst_near_first_index_never_confirms);
    RUN_TEST(test_bogus_first_candidate_is_replaced_by_real_index);
    RUN_TEST(test_quarter_turn_after_index_adds_half_pi);
    RUN_TEST(test_angle_wraps_into_minus_pi_to_pi);
    RUN_TEST(test_negative_direction_sign_reverses_angle);
    RUN_TEST(test_exact_revolution_between_indexes_has_zero_error);
    RUN_TEST(test_lost_counts_are_reported_and_angle_resyncs);
    RUN_TEST(test_reverse_revolution_has_zero_error);
    RUN_TEST(test_close_index_after_confirmation_is_ignored_as_glitch);
    RUN_TEST(test_speed_is_reported_before_angle_is_known);
    return UNITY_END();
}

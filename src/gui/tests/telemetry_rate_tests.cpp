#include "core/ring_buffer.h"
#include "core/telemetry_rate.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
Telemetry sample_at(double time_seconds) {
    Telemetry telemetry{};
    telemetry.time_seconds = time_seconds;
    return telemetry;
}

void test_empty_history_has_zero_rate() {
    const RingBuffer<Telemetry> history{10};
    PENDULUM_CHECK_NEAR(telemetry_rate_hertz(history, 5.0, 1.0), 0.0, 1e-12);
}

void test_counts_only_samples_inside_window() {
    RingBuffer<Telemetry> history{100};
    for (int index = 0; index < 20; ++index) {
        history.push(sample_at(0.1 * index)); // 10 Hz from 0.0 to 1.9
    }
    PENDULUM_CHECK_NEAR(telemetry_rate_hertz(history, 1.95, 1.0), 10.0, 1e-9);
    PENDULUM_CHECK_NEAR(telemetry_rate_hertz(history, 1.95, 0.5), 10.0, 1e-9);
}

void test_old_samples_give_zero_rate() {
    RingBuffer<Telemetry> history{10};
    history.push(sample_at(1.0));
    PENDULUM_CHECK_NEAR(telemetry_rate_hertz(history, 10.0, 1.0), 0.0, 1e-12);
}

void test_invalid_window_gives_zero_rate() {
    RingBuffer<Telemetry> history{10};
    history.push(sample_at(1.0));
    PENDULUM_CHECK_NEAR(telemetry_rate_hertz(history, 1.0, 0.0), 0.0, 1e-12);
}
} // namespace

int main() {
    pendulum::gui::testing::run_test("empty_history", test_empty_history_has_zero_rate);
    pendulum::gui::testing::run_test("window_count", test_counts_only_samples_inside_window);
    pendulum::gui::testing::run_test("old_samples", test_old_samples_give_zero_rate);
    pendulum::gui::testing::run_test("invalid_window", test_invalid_window_gives_zero_rate);
    return pendulum::gui::testing::finish_tests();
}

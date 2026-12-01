#include <memory>
#include <optional>
#include <string>

#include "core/pendulum_link.h"
#include "core/reconnect_policy.h"
#include "core/simulated_serial_port.h"
#include "fake_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;
using pendulum::gui::testing::FakeSerialPort;

namespace {
constexpr const char* kPortName = "COM7";

// Runs the way the app does each frame; returns whether an attempt opened the port.
struct Harness {
    Harness() {
        auto fake_port = std::make_unique<FakeSerialPort>();
        port = fake_port.get();
        link = std::make_unique<PendulumLink>(std::move(fake_port));
    }

    void connect_by_hand(double now_seconds) {
        PENDULUM_CHECK(link->connect(kPortName));
        policy.note_user_connected(kPortName);
        port->queue_incoming("mode,idle\n0.0,0.0,3.1,0.0\n");
        link->poll(now_seconds);
    }

    // One frame: poll, let the policy decide, try the port when it says so.
    void frame(double now_seconds) {
        link->poll(now_seconds);
        const std::optional<std::string> port_to_open =
            policy.update(link->is_connected(), now_seconds, link->is_auto_reconnect_safe());
        if (port_to_open) {
            ++attempt_count;
            attempted_port = *port_to_open;
            policy.note_attempt_result(link->connect(*port_to_open), now_seconds);
        }
    }

    ReconnectPolicy policy;
    FakeSerialPort* port{nullptr};
    std::unique_ptr<PendulumLink> link;
    int attempt_count{0};
    std::string attempted_port;
};

void test_unexpected_drop_retries_every_second_until_it_opens() {
    Harness harness;
    harness.connect_by_hand(0.0);
    harness.frame(0.1);
    PENDULUM_CHECK(!harness.policy.is_reconnecting());

    harness.port->should_fail_read = true; // the cable is pulled
    harness.port->should_fail_open = true;
    harness.frame(0.2);
    PENDULUM_CHECK(!harness.link->is_connected());
    PENDULUM_CHECK(harness.policy.is_reconnecting());
    PENDULUM_CHECK(harness.attempt_count == 0);

    for (double now = 0.3; now < 1.19; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 0); // first retry one second after the drop
    harness.frame(1.2);
    PENDULUM_CHECK(harness.attempt_count == 1);
    PENDULUM_CHECK(harness.attempted_port == kPortName);
    for (double now = 1.3; now < 2.19; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 1);
    harness.frame(2.2);
    PENDULUM_CHECK(harness.attempt_count == 2);
    harness.frame(3.2);
    PENDULUM_CHECK(harness.attempt_count == 3);
    PENDULUM_CHECK(harness.policy.is_reconnecting());

    // The cable is back.
    harness.port->should_fail_open = false;
    harness.port->should_fail_read = false;
    harness.frame(4.2);
    PENDULUM_CHECK(harness.attempt_count == 4);
    PENDULUM_CHECK(harness.link->is_connected());
    PENDULUM_CHECK(!harness.policy.is_reconnecting());
    for (double now = 4.3; now < 8.0; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 4); // no more attempts once connected
}

void test_reconnecting_resends_nothing() {
    Harness harness;
    harness.connect_by_hand(0.0);
    PENDULUM_CHECK(harness.link->send_set_controller(ControllerKind::Manual).has_value());
    harness.port->written_lines.clear();

    harness.port->should_fail_read = true;
    harness.frame(0.2);
    harness.port->should_fail_read = false;
    harness.frame(1.2); // reconnects
    PENDULUM_CHECK(harness.link->is_connected());
    harness.frame(1.5);
    harness.frame(2.5);
    PENDULUM_CHECK(harness.port->count_written("set_controller,1,manual\n") == 0);
    PENDULUM_CHECK(harness.link->confirmed_controller() == std::nullopt);
    for (const std::string& line : harness.port->written_lines) {
        PENDULUM_CHECK(line == "heartbeat\n"); // only the link's own heartbeat
    }
}

void test_no_auto_reconnect_while_the_stop_is_unreleased() {
    Harness harness;
    harness.connect_by_hand(0.0);
    const std::optional<int> stop_id = harness.link->emergency_stop();
    PENDULUM_CHECK(stop_id.has_value());
    harness.port->queue_incoming("ack," + std::to_string(*stop_id) + ",1\n");
    harness.frame(0.1);
    harness.port->should_fail_read = true;
    harness.frame(0.2);
    PENDULUM_CHECK(!harness.link->is_connected());
    harness.port->should_fail_read = false;
    for (double now = 0.3; now < 10.0; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 0);
    PENDULUM_CHECK(!harness.policy.is_reconnecting());
    PENDULUM_CHECK(harness.policy.is_held_back_by_safety());
    PENDULUM_CHECK(!harness.link->is_connected());
}

void test_user_disconnect_never_retries() {
    Harness harness;
    harness.connect_by_hand(0.0);
    harness.link->disconnect();
    harness.policy.note_user_disconnected();
    for (double now = 0.1; now < 10.0; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 0);
    PENDULUM_CHECK(!harness.policy.is_reconnecting());
}

void test_cancel_stops_the_retries() {
    Harness harness;
    harness.connect_by_hand(0.0);
    harness.port->should_fail_read = true;
    harness.port->should_fail_open = true;
    harness.frame(0.2);
    harness.frame(1.2);
    PENDULUM_CHECK(harness.attempt_count == 1);
    harness.policy.note_user_disconnected(); // the Cancel button
    PENDULUM_CHECK(!harness.policy.is_reconnecting());
    for (double now = 1.3; now < 10.0; now += 0.1) {
        harness.frame(now);
    }
    PENDULUM_CHECK(harness.attempt_count == 1);
}

void test_simulator_never_reconnects() {
    ReconnectPolicy policy;
    policy.note_user_connected(kSimulationPortName);
    PENDULUM_CHECK(!policy.update(true, 0.0).has_value());
    PENDULUM_CHECK(!policy.update(false, 0.1).has_value());
    PENDULUM_CHECK(!policy.update(false, 5.0).has_value());
    PENDULUM_CHECK(!policy.is_reconnecting());
}

void test_a_second_drop_after_reconnecting_is_handled() {
    Harness harness;
    harness.connect_by_hand(0.0);
    harness.port->should_fail_read = true;
    harness.frame(0.2);
    harness.port->should_fail_read = false;
    harness.frame(1.2);
    PENDULUM_CHECK(harness.link->is_connected());
    harness.port->queue_incoming("0.0,0.0,3.1,0.0\n");
    harness.frame(1.3);

    harness.port->should_fail_read = true;
    harness.frame(1.4);
    PENDULUM_CHECK(harness.policy.is_reconnecting());
    harness.port->should_fail_read = false;
    harness.frame(2.0);
    PENDULUM_CHECK(harness.attempt_count == 1); // not yet: the second drop was at 1.4
    harness.frame(2.4);
    PENDULUM_CHECK(harness.attempt_count == 2);
    PENDULUM_CHECK(harness.link->is_connected());
}

void test_manual_connect_while_retrying_ends_the_retries() {
    ReconnectPolicy policy;
    policy.note_user_connected(kPortName);
    PENDULUM_CHECK(!policy.update(false, 0.0).has_value());
    PENDULUM_CHECK(policy.is_reconnecting());
    PENDULUM_CHECK(!policy.update(true, 0.5).has_value()); // opened some other way
    PENDULUM_CHECK(!policy.is_reconnecting());
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("drop_retries_every_second", test_unexpected_drop_retries_every_second_until_it_opens);
    run_test("reconnect_resends_nothing", test_reconnecting_resends_nothing);
    run_test("no_auto_reconnect_unreleased_stop", test_no_auto_reconnect_while_the_stop_is_unreleased);
    run_test("user_disconnect_no_retry", test_user_disconnect_never_retries);
    run_test("cancel_stops_retries", test_cancel_stops_the_retries);
    run_test("simulator_never_reconnects", test_simulator_never_reconnects);
    run_test("second_drop", test_a_second_drop_after_reconnecting_is_handled);
    run_test("connected_elsewhere", test_manual_connect_while_retrying_ends_the_retries);
    return pendulum::gui::testing::finish_tests();
}

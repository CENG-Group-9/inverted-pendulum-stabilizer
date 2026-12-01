#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <string>

#include "core/pendulum_link.h"
#include "core/run_metrics.h"
#include "core/session_log.h"
#include "core/simulated_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kTolerance = 1e-9;
constexpr double kSampleStepSeconds = 0.02;
constexpr double kHangingAngleRadians = std::numbers::pi;

// Time of the sample with this index; events use it too so equal times are exactly equal.
double at(int index) { return index * kSampleStepSeconds; }

Telemetry make_sample(int index, double position, double velocity, double angle) {
    return Telemetry{position, velocity, angle, 0.0, at(index)};
}

void add_samples(SessionData& session, int first_index, int last_index,
                 const std::function<Telemetry(int)>& make) {
    for (int index = first_index; index <= last_index; ++index) {
        session.samples.push_back(make(index));
    }
}

void add_hanging_samples(SessionData& session, int first_index, int last_index) {
    add_samples(session, first_index, last_index,
                [](int index) { return make_sample(index, 0.0, 0.0, kHangingAngleRadians); });
}

void add_mode(SessionData& session, double time_seconds, PendulumMode mode) {
    session.events.push_back({time_seconds, ModeLine{mode}});
}

void add_fault(SessionData& session, double time_seconds, const std::string& name) {
    session.events.push_back({time_seconds, FaultLine{name}});
}

void add_command(SessionData& session, double time_seconds, const Command& command) {
    session.events.push_back({time_seconds, command});
}

void add_ack(SessionData& session, double time_seconds, int id, bool is_accepted) {
    session.events.push_back({time_seconds, Ack{id, is_accepted, {}}});
}

void select_controller(SessionData& session, double time_seconds, int id, ControllerKind controller,
                       bool is_accepted) {
    add_command(session, time_seconds,
                Command{.id = id, .kind = CommandKind::SetController, .controller = controller});
    add_ack(session, time_seconds + 0.05, id, is_accepted);
}

// One lqr run: hanging, swing-up from 1.0 s, rod within the catch band from 4.0 s, stabilize from
// 5.0 s, within the settle band from 6.0 s, operator idle at 10.0 s.
SessionData make_caught_run_session() {
    SessionData session;
    select_controller(session, 0.0, 1, ControllerKind::Lqr, true);
    add_samples(session, 0, 500, [](int index) {
        double position{0.0};
        double velocity{0.0};
        double angle{kHangingAngleRadians};
        if (index == 10) {
            position = 0.4; // before the run: must not count
        }
        if (index == 120) {
            position = -0.2;
        }
        if (index == 150) {
            velocity = -0.3;
        }
        if (index >= 200) {
            angle = 0.1;
        }
        if (index >= 300) {
            angle = 0.02;
        }
        return make_sample(index, position, velocity, angle);
    });
    add_mode(session, 0.0, PendulumMode::Idle);
    add_mode(session, at(50), PendulumMode::SwingUp);
    add_mode(session, at(250), PendulumMode::Stabilize);
    add_mode(session, at(500), PendulumMode::Idle);
    return session;
}

void test_caught_run_metrics() {
    const std::vector<RunMetrics> runs = compute_run_metrics(make_caught_run_session());
    PENDULUM_CHECK(runs.size() == 1);
    if (runs.size() != 1) {
        return;
    }
    const RunMetrics& run = runs.front();
    PENDULUM_CHECK(run.controller == ControllerKind::Lqr);
    PENDULUM_CHECK_NEAR(run.start_time_seconds, 1.0, kTolerance);
    PENDULUM_CHECK_NEAR(run.duration_seconds, 9.0, kTolerance);
    PENDULUM_CHECK(run.swing_up_seconds.has_value());
    PENDULUM_CHECK_NEAR(run.swing_up_seconds.value_or(-1.0), 3.0, kTolerance);
    PENDULUM_CHECK(run.settle_seconds.has_value());
    PENDULUM_CHECK_NEAR(run.settle_seconds.value_or(-1.0), 1.0, kTolerance);
    // 50 stabilize samples at 0.1 rad then 201 at 0.02 rad (both run ends included).
    PENDULUM_CHECK(run.stabilized_rod_angle_rms_radians.has_value());
    PENDULUM_CHECK_NEAR(run.stabilized_rod_angle_rms_radians.value_or(-1.0),
                        std::sqrt((50 * 0.01 + 201 * 0.0004) / 251.0), kTolerance);
    PENDULUM_CHECK_NEAR(run.max_cart_position_meters, 0.2, kTolerance);
    PENDULUM_CHECK_NEAR(run.max_cart_velocity_meters_per_second, 0.3, kTolerance);
    PENDULUM_CHECK(run.end == RunEnd::OperatorIdle);
    PENDULUM_CHECK(run.fault_name.empty());
    PENDULUM_CHECK(run.sample_count == 451);
}

void test_emergency_stop_ends_a_run_and_another_follows() {
    SessionData session;
    add_hanging_samples(session, 0, 400);
    add_mode(session, 0.0, PendulumMode::SwingUp);
    add_command(session, 2.0, Command{.id = 5, .kind = CommandKind::EmergencyStop});
    add_mode(session, 2.1, PendulumMode::EmergencyStop); // after the run: no second run
    add_mode(session, 3.0, PendulumMode::Idle);
    add_mode(session, 5.0, PendulumMode::Stabilize);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 2);
    if (runs.size() != 2) {
        return;
    }
    PENDULUM_CHECK(runs[0].end == RunEnd::EmergencyStop);
    PENDULUM_CHECK_NEAR(runs[0].duration_seconds, 2.0, kTolerance);
    PENDULUM_CHECK(!runs[0].controller.has_value());
    PENDULUM_CHECK(!runs[0].swing_up_seconds.has_value()); // never caught
    PENDULUM_CHECK(!runs[0].settle_seconds.has_value());
    PENDULUM_CHECK(!runs[0].stabilized_rod_angle_rms_radians.has_value());
    // A run begun in stabilize has no swing-up and is still running at the end of the data.
    PENDULUM_CHECK(runs[1].end == RunEnd::StillRunning);
    PENDULUM_CHECK_NEAR(runs[1].start_time_seconds, 5.0, kTolerance);
    PENDULUM_CHECK_NEAR(runs[1].duration_seconds, at(400) - 5.0, kTolerance);
    PENDULUM_CHECK(!runs[1].swing_up_seconds.has_value());
}

void test_emergency_stop_mode_alone_also_ends_a_run() {
    SessionData session;
    add_hanging_samples(session, 0, 200);
    add_mode(session, 1.0, PendulumMode::SwingUp);
    add_mode(session, 2.0, PendulumMode::EmergencyStop);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 1 && runs.front().end == RunEnd::EmergencyStop);
    PENDULUM_CHECK(runs.size() == 1 && std::abs(runs.front().duration_seconds - 1.0) < kTolerance);
}

void test_fault_ends_a_run_in_either_event_order() {
    SessionData session;
    add_hanging_samples(session, 0, 1000);
    // Fault line first, then the mode.
    add_mode(session, 1.0, PendulumMode::SwingUp);
    add_fault(session, 2.0, "motor_stall");
    add_mode(session, 2.0, PendulumMode::Fault);
    add_mode(session, 3.0, PendulumMode::Idle);
    // Mode first, then the fault line within the naming window.
    add_mode(session, 4.0, PendulumMode::Stabilize);
    add_mode(session, 5.0, PendulumMode::Fault);
    add_fault(session, 5.2, "limit_switch");
    add_mode(session, 6.0, PendulumMode::Idle);
    // A fault line alone, while the mode stays.
    add_mode(session, 7.0, PendulumMode::SwingUp);
    add_fault(session, 8.0, "encoder_lost");
    // The mode names no fault and none is near.
    add_mode(session, 9.0, PendulumMode::Idle);
    add_mode(session, 10.0, PendulumMode::SwingUp);
    add_mode(session, 11.0, PendulumMode::Fault);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 4);
    if (runs.size() != 4) {
        return;
    }
    PENDULUM_CHECK(runs[0].end == RunEnd::Fault && runs[0].fault_name == "motor_stall");
    PENDULUM_CHECK_NEAR(runs[0].duration_seconds, 1.0, kTolerance);
    PENDULUM_CHECK(runs[1].end == RunEnd::Fault && runs[1].fault_name == "limit_switch");
    PENDULUM_CHECK(runs[2].end == RunEnd::Fault && runs[2].fault_name == "encoder_lost");
    PENDULUM_CHECK_NEAR(runs[2].duration_seconds, 1.0, kTolerance);
    PENDULUM_CHECK(runs[3].end == RunEnd::Fault && runs[3].fault_name == "unknown");
}

void test_old_faults_do_not_name_a_new_fault_run() {
    SessionData session;
    add_hanging_samples(session, 0, 500);
    add_mode(session, 1.0, PendulumMode::SwingUp);
    add_fault(session, 2.0, "motor_stall");
    add_mode(session, 3.0, PendulumMode::Idle);
    add_mode(session, 4.0, PendulumMode::SwingUp);
    add_mode(session, 6.0, PendulumMode::Fault);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 2);
    if (runs.size() == 2) {
        PENDULUM_CHECK(runs[1].end == RunEnd::Fault && runs[1].fault_name == "unknown");
    }
}

void test_closing_the_link_ends_a_run_and_forgets_the_controller() {
    SessionData session;
    add_hanging_samples(session, 0, 600);
    select_controller(session, 0.0, 1, ControllerKind::Lqr, true);
    add_mode(session, 1.0, PendulumMode::SwingUp);
    add_fault(session, 3.0, kLinkClosedFaultName);
    add_mode(session, 5.0, PendulumMode::SwingUp); // a new link: controller not confirmed again
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 2);
    if (runs.size() != 2) {
        return;
    }
    PENDULUM_CHECK(runs[0].end == RunEnd::LinkClosed && runs[0].controller == ControllerKind::Lqr);
    PENDULUM_CHECK(runs[0].fault_name.empty());
    PENDULUM_CHECK(!runs[1].controller.has_value());
    PENDULUM_CHECK(runs[1].end == RunEnd::StillRunning);
}

void test_controller_is_the_one_the_device_confirmed() {
    SessionData session;
    add_hanging_samples(session, 0, 600);
    select_controller(session, 0.0, 1, ControllerKind::Rl, false); // rejected: not confirmed
    add_mode(session, 1.0, PendulumMode::Stabilize);
    add_mode(session, 2.0, PendulumMode::Idle);
    select_controller(session, 2.5, 2, ControllerKind::Manual, true);
    add_mode(session, 3.0, PendulumMode::Stabilize);
    add_mode(session, 4.0, PendulumMode::Idle);
    select_controller(session, 4.5, 3, ControllerKind::Lqr, true);
    // The next run starts before the change is acked: it still belongs to the old controller.
    add_command(session, 5.0, Command{.id = 4, .kind = CommandKind::SetController,
                                       .controller = ControllerKind::Rl});
    add_mode(session, 5.1, PendulumMode::Stabilize);
    add_ack(session, 5.2, 4, true);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 3);
    if (runs.size() == 3) {
        PENDULUM_CHECK(!runs[0].controller.has_value());
        PENDULUM_CHECK(runs[1].controller == ControllerKind::Manual);
        PENDULUM_CHECK(runs[2].controller == ControllerKind::Lqr);
    }
}

void test_dwell_must_be_unbroken_and_long_enough() {
    SessionData session;
    // Inside the catch band for 0.5 s, out for a moment, then in again for 2 s.
    add_samples(session, 0, 300, [](int index) {
        double angle{kHangingAngleRadians};
        if (index >= 50 && index < 75) {
            angle = 0.1;
        } else if (index >= 76) {
            angle = 0.1;
        }
        return make_sample(index, 0.0, 0.0, angle);
    });
    add_mode(session, 0.0, PendulumMode::SwingUp);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 1);
    if (runs.size() == 1) {
        PENDULUM_CHECK(runs[0].swing_up_seconds.has_value());
        PENDULUM_CHECK_NEAR(runs[0].swing_up_seconds.value_or(-1.0), at(76), kTolerance);
    }

    // Shorter than the hold time: not caught.
    SessionData short_session;
    add_samples(short_session, 0, 200, [](int index) {
        return make_sample(index, 0.0, 0.0, (index >= 100 && index < 140) ? 0.0 : kHangingAngleRadians);
    });
    add_mode(short_session, 0.0, PendulumMode::SwingUp);
    const std::vector<RunMetrics> short_runs = compute_run_metrics(short_session);
    PENDULUM_CHECK(short_runs.size() == 1 && !short_runs[0].swing_up_seconds.has_value());
}

void test_settling_needs_the_cart_at_its_target() {
    SessionData session;
    // The rod is upright but the cart sits 0.1 m from the target 0.2 m: never settled.
    add_samples(session, 0, 300, [](int index) { return make_sample(index, 0.3, 0.0, 0.0); });
    add_command(session, 0.0, Command{.id = 1, .kind = CommandKind::SetTarget,
                                       .target_cart_position_meters = 0.2});
    add_ack(session, 0.1, 1, true);
    add_mode(session, 0.5, PendulumMode::Stabilize);
    std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 1 && !runs[0].settle_seconds.has_value());

    // At the target 0.2 m it settles at once.
    SessionData settled;
    settled.events = session.events;
    add_samples(settled, 0, 300, [](int index) { return make_sample(index, 0.21, 0.0, 0.0); });
    runs = compute_run_metrics(settled);
    PENDULUM_CHECK(runs.size() == 1 && runs[0].settle_seconds.has_value());
    PENDULUM_CHECK(runs.size() == 1 && std::abs(runs[0].settle_seconds.value_or(-1.0)) < kTolerance + kSampleStepSeconds);
}

void test_hold_upright_resets_the_target_to_zero() {
    SessionData session;
    // set_target 0.2 in idle, then hold_upright: the device starts the run at target 0.
    add_command(session, 0.0, Command{.id = 1, .kind = CommandKind::SetTarget,
                                       .target_cart_position_meters = 0.2});
    add_ack(session, 0.05, 1, true);
    add_command(session, 0.2, Command{.id = 2, .kind = CommandKind::HoldUpright});
    add_ack(session, 0.25, 2, true);
    add_mode(session, 0.3, PendulumMode::Stabilize);
    add_samples(session, 0, 300, [](int index) { return make_sample(index, 0.0, 0.0, 0.0); });
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 1 && runs[0].settle_seconds.has_value());

    // The same when the mode line comes before the ack.
    SessionData mode_first;
    add_command(mode_first, 0.0, Command{.id = 1, .kind = CommandKind::SetTarget,
                                          .target_cart_position_meters = 0.2});
    add_ack(mode_first, 0.05, 1, true);
    add_command(mode_first, 0.2, Command{.id = 2, .kind = CommandKind::HoldUpright});
    add_mode(mode_first, 0.25, PendulumMode::Stabilize);
    add_ack(mode_first, 0.3, 2, true);
    add_samples(mode_first, 0, 300, [](int index) { return make_sample(index, 0.0, 0.0, 0.0); });
    const std::vector<RunMetrics> mode_first_runs = compute_run_metrics(mode_first);
    PENDULUM_CHECK(mode_first_runs.size() == 1 && mode_first_runs[0].settle_seconds.has_value());
}

void test_set_target_during_a_run_moves_the_settle_target() {
    SessionData session;
    // The cart sits at 0.3 m the whole time; the target is 0 until set_target 0.3 is acked.
    add_samples(session, 0, 300, [](int index) { return make_sample(index, 0.3, 0.0, 0.0); });
    add_mode(session, 0.5, PendulumMode::Stabilize);
    add_command(session, 3.0, Command{.id = 1, .kind = CommandKind::SetTarget,
                                       .target_cart_position_meters = 0.3});
    add_ack(session, 3.05, 1, true);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    PENDULUM_CHECK(runs.size() == 1 && runs[0].settle_seconds.has_value());
    if (runs.size() == 1 && runs[0].settle_seconds) {
        PENDULUM_CHECK_NEAR(*runs[0].settle_seconds, at(153) - 0.5, kTolerance);
    }

    // A rejected set_target changes nothing.
    SessionData rejected;
    add_samples(rejected, 0, 300, [](int index) { return make_sample(index, 0.3, 0.0, 0.0); });
    add_mode(rejected, 0.5, PendulumMode::Stabilize);
    add_command(rejected, 3.0, Command{.id = 1, .kind = CommandKind::SetTarget,
                                        .target_cart_position_meters = 0.3});
    add_ack(rejected, 3.05, 1, false);
    const std::vector<RunMetrics> rejected_runs = compute_run_metrics(rejected);
    PENDULUM_CHECK(rejected_runs.size() == 1 && !rejected_runs[0].settle_seconds.has_value());
}

void test_a_data_gap_breaks_the_hold() {
    SessionData session;
    // Upright samples at 0.0 .. 0.4 s, then nothing until 1.5 s, then upright again to 2.0 s.
    add_samples(session, 0, 20, [](int index) { return make_sample(index, 0.0, 0.0, 0.0); });
    add_samples(session, 75, 100, [](int index) { return make_sample(index, 0.0, 0.0, 0.0); });
    add_mode(session, 0.0, PendulumMode::Stabilize);
    const std::vector<RunMetrics> runs = compute_run_metrics(session);
    // Without the gap rule 0.0 .. 1.5 would count as an unbroken second.
    PENDULUM_CHECK(runs.size() == 1 && !runs[0].settle_seconds.has_value());
}

void test_no_events_means_no_runs() {
    PENDULUM_CHECK(compute_run_metrics(SessionData{}).empty());
    SessionData session;
    add_hanging_samples(session, 0, 50);
    add_mode(session, 0.0, PendulumMode::Idle);
    PENDULUM_CHECK(compute_run_metrics(session).empty());
}

RunMetrics make_run(std::optional<ControllerKind> controller, std::optional<double> settle,
                    double max_position) {
    RunMetrics run;
    run.controller = controller;
    run.settle_seconds = settle;
    run.max_cart_position_meters = max_position;
    return run;
}

void test_summary_by_controller() {
    std::vector<RunMetrics> runs;
    runs.push_back(make_run(ControllerKind::Lqr, 1.0, 0.1));
    runs.push_back(make_run(ControllerKind::Lqr, 3.0, 0.3));
    runs.push_back(make_run(ControllerKind::Lqr, std::nullopt, 0.2));
    runs.push_back(make_run(ControllerKind::Rl, 2.0, 0.05));
    runs.push_back(make_run(std::nullopt, std::nullopt, 0.4));
    const std::vector<ControllerSummary> summaries = summarize_by_controller(runs);
    PENDULUM_CHECK(summaries.size() == 3); // manual has no runs
    if (summaries.size() != 3) {
        return;
    }
    PENDULUM_CHECK(summaries[0].controller == ControllerKind::Lqr);
    PENDULUM_CHECK(summaries[0].run_count == 3 && summaries[0].caught_count == 2);
    PENDULUM_CHECK(summaries[0].settle_seconds.count == 2);
    PENDULUM_CHECK_NEAR(summaries[0].settle_seconds.mean, 2.0, kTolerance);
    PENDULUM_CHECK_NEAR(summaries[0].settle_seconds.best, 1.0, kTolerance);
    PENDULUM_CHECK_NEAR(summaries[0].max_cart_position_meters.mean, 0.2, kTolerance);
    PENDULUM_CHECK_NEAR(summaries[0].max_cart_position_meters.best, 0.1, kTolerance);
    PENDULUM_CHECK(summaries[0].swing_up_seconds.count == 0);
    PENDULUM_CHECK(summaries[1].controller == ControllerKind::Rl);
    PENDULUM_CHECK(!summaries[2].controller.has_value());
    PENDULUM_CHECK(summaries[2].caught_count == 0);
    PENDULUM_CHECK(summarize_by_controller({}).empty());
}

void test_runs_export_as_csv() {
    std::vector<RunMetrics> runs = compute_run_metrics(make_caught_run_session());
    RunMetrics faulted;
    faulted.end = RunEnd::Fault;
    faulted.fault_name = "a,b";
    runs.push_back(faulted);
    const std::string csv = run_metrics_to_csv(runs);
    PENDULUM_CHECK(csv.starts_with("run,controller,start_seconds,"));
    PENDULUM_CHECK(csv.find("\n1,lqr,1.0000,9.0000,3.0000,1.0000,") != std::string::npos);
    PENDULUM_CHECK(csv.find(",operator_idle,\n") != std::string::npos);
    PENDULUM_CHECK(csv.find("\n2,unknown,0.0000,0.0000,,,,0.0000,0.0000,fault,a b\n") != std::string::npos);
}

constexpr double kFrameSeconds = 0.02;

struct FakeClock {
    double now_seconds{50.0};
    SimulatedSerialPort::Clock as_function() {
        return [this] { return now_seconds; };
    }
};

void poll_for(PendulumLink& link, FakeClock& clock, double duration_seconds) {
    const int frame_count = static_cast<int>(duration_seconds / kFrameSeconds + 0.5);
    for (int frame = 0; frame < frame_count; ++frame) {
        clock.now_seconds += kFrameSeconds;
        link.poll(clock.now_seconds);
    }
}

// A whole run through the simulator and the real link: lqr, swing-up, hold, idle.
void test_end_to_end_with_the_simulator() {
    FakeClock clock;
    PendulumLink link{std::make_unique<SimulatedSerialPort>(clock.as_function())};
    SessionLog log;
    link.add_observer(&log);
    PENDULUM_CHECK(link.connect(kSimulationPortName));
    poll_for(link, clock, 0.5);
    PENDULUM_CHECK(link.send_set_controller(ControllerKind::Lqr).has_value());
    poll_for(link, clock, 0.2);
    PENDULUM_CHECK(link.confirmed_controller() == ControllerKind::Lqr);

    PENDULUM_CHECK(link.send(CommandKind::SwingUp).has_value());
    bool is_stabilizing = false;
    for (int frame = 0; frame < 750 && !is_stabilizing; ++frame) {
        poll_for(link, clock, kFrameSeconds);
        is_stabilizing = link.mode() == PendulumMode::Stabilize;
    }
    PENDULUM_CHECK(is_stabilizing);
    PENDULUM_CHECK(link.send(CommandKind::HoldUpright).has_value());
    poll_for(link, clock, 8.0);
    PENDULUM_CHECK(link.send(CommandKind::Idle).has_value());
    poll_for(link, clock, 0.3);

    const std::vector<RunMetrics> runs = compute_run_metrics(log.data());
    PENDULUM_CHECK(runs.size() == 1);
    if (runs.size() != 1) {
        return;
    }
    const RunMetrics& run = runs.front();
    PENDULUM_CHECK(run.controller == ControllerKind::Lqr);
    PENDULUM_CHECK(run.end == RunEnd::OperatorIdle);
    PENDULUM_CHECK(run.swing_up_seconds.has_value());
    PENDULUM_CHECK(run.swing_up_seconds.value_or(-1.0) > 0.5 && run.swing_up_seconds.value_or(99.0) < 15.0);
    PENDULUM_CHECK(run.settle_seconds.has_value());
    PENDULUM_CHECK(run.settle_seconds.value_or(-1.0) >= 0.0 && run.settle_seconds.value_or(99.0) < 8.0);
    PENDULUM_CHECK(run.stabilized_rod_angle_rms_radians.has_value());
    PENDULUM_CHECK(run.stabilized_rod_angle_rms_radians.value_or(9.0) < 0.2);
    PENDULUM_CHECK(run.max_cart_position_meters > 0.0 &&
                   run.max_cart_position_meters < kRailHalfTravelMeters);
    PENDULUM_CHECK(run.max_cart_velocity_meters_per_second > 0.0);
    PENDULUM_CHECK(run.duration_seconds > 8.0);
    PENDULUM_CHECK(run.sample_count > 400);

    // The same session cut by an emergency stop ends as one.
    PENDULUM_CHECK(link.send(CommandKind::SwingUp).has_value());
    poll_for(link, clock, 1.0);
    PENDULUM_CHECK(link.emergency_stop().has_value());
    poll_for(link, clock, 0.3);
    const std::vector<RunMetrics> after_stop = compute_run_metrics(log.data());
    PENDULUM_CHECK(after_stop.size() == 2);
    if (after_stop.size() == 2) {
        PENDULUM_CHECK(after_stop[1].end == RunEnd::EmergencyStop);
        PENDULUM_CHECK(after_stop[1].controller == ControllerKind::Lqr);
        PENDULUM_CHECK(!after_stop[1].swing_up_seconds.has_value());
    }
    link.remove_observer(&log);
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("caught run", test_caught_run_metrics);
    run_test("e-stop and second run", test_emergency_stop_ends_a_run_and_another_follows);
    run_test("e-stop mode alone", test_emergency_stop_mode_alone_also_ends_a_run);
    run_test("fault orders", test_fault_ends_a_run_in_either_event_order);
    run_test("old faults", test_old_faults_do_not_name_a_new_fault_run);
    run_test("link closed", test_closing_the_link_ends_a_run_and_forgets_the_controller);
    run_test("confirmed controller", test_controller_is_the_one_the_device_confirmed);
    run_test("dwell", test_dwell_must_be_unbroken_and_long_enough);
    run_test("settling target", test_settling_needs_the_cart_at_its_target);
    run_test("hold upright resets target", test_hold_upright_resets_the_target_to_zero);
    run_test("set target during run", test_set_target_during_a_run_moves_the_settle_target);
    run_test("data gap breaks hold", test_a_data_gap_breaks_the_hold);
    run_test("no runs", test_no_events_means_no_runs);
    run_test("summary", test_summary_by_controller);
    run_test("csv export", test_runs_export_as_csv);
    run_test("end to end", test_end_to_end_with_the_simulator);
    return pendulum::gui::testing::finish_tests();
}

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>

#include "core/cart_pole_simulator.h"
#include "core/simulation_constants.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
constexpr double kTickSeconds = 0.02;
constexpr double kRadiansPerDegree = std::numbers::pi / 180.0;
constexpr double kHangingRadians = std::numbers::pi;

double radians(double degrees) {
    return degrees * kRadiansPerDegree;
}

double degrees(double angle_radians) {
    return angle_radians / kRadiansPerDegree;
}

Command make_command(CommandKind kind, int id = 1) {
    return Command{.id = id, .kind = kind};
}

Command set_target_command(double meters, int id = 1) {
    return Command{.id = id, .kind = CommandKind::SetTarget, .target_cart_position_meters = meters};
}

Command drive_command(double meters_per_second, int id = 1) {
    return Command{.id = id,
                   .kind = CommandKind::Drive,
                   .drive_velocity_meters_per_second = meters_per_second};
}

Command set_controller_command(ControllerKind controller, int id = 1) {
    return Command{.id = id, .kind = CommandKind::SetController, .controller = controller};
}

// Steps in 20 ms ticks like the app does and calls on_tick after each; returns the last sample.
Telemetry run(CartPoleSimulator& simulator, double duration_seconds,
              const std::function<void(const Telemetry&)>& on_tick = {}) {
    const int tick_count = static_cast<int>(std::lround(duration_seconds / kTickSeconds));
    for (int tick = 0; tick < tick_count; ++tick) {
        simulator.advance(kTickSeconds);
        if (on_tick) {
            on_tick(simulator.telemetry());
        }
    }
    return simulator.telemetry();
}

// Runs a swing-up command until stabilize; the time it took, or -1 when never caught or faulted.
double seconds_until_caught(CartPoleSimulator& simulator, const Command& command,
                            double limit_seconds) {
    PENDULUM_CHECK(simulator.handle_command(command).is_accepted);
    const double start_seconds = simulator.elapsed_seconds();
    double caught_seconds = -1.0;
    run(simulator, limit_seconds, [&](const Telemetry&) {
        if (caught_seconds < 0.0 && simulator.mode() == PendulumMode::Stabilize) {
            caught_seconds = simulator.elapsed_seconds() - start_seconds;
        }
    });
    return caught_seconds;
}

void test_rig_constants_match_the_dart_model() {
    PENDULUM_CHECK_NEAR(kRodMassKilograms, 0.025, 0.001);
    PENDULUM_CHECK_NEAR(kPulleyRadiusMeters, 0.00637, 1e-5);
    PENDULUM_CHECK_NEAR(kMotorTorqueConstantNewtonMetersPerAmpere, 0.1146, 1e-4);
    PENDULUM_CHECK_NEAR(kMotorReflectedMassKilograms, 2.47, 0.05);
    PENDULUM_CHECK(kMotorEncoderCountsPerRevolution == 440);
    PENDULUM_CHECK_NEAR(kMotorNoLoadAngularSpeedRadiansPerSecond * kPulleyRadiusMeters, 0.67, 0.01);
    PENDULUM_CHECK_NEAR(kMotorTorqueConstantNewtonMetersPerAmpere * kMotorStallCurrentAmperes, 0.344,
                        0.001);
}

void test_hanging_rod_at_rest_stays_at_rest() {
    CartPoleSimulator simulator{{.rod_angle_radians = kHangingRadians}};
    const Telemetry last = run(simulator, 5.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Idle);
    PENDULUM_CHECK_NEAR(std::abs(simulator.true_rod_angle_radians()), kHangingRadians, 1e-6);
    PENDULUM_CHECK_NEAR(simulator.true_cart_position_meters(), 0.0, 1e-9);
    PENDULUM_CHECK_NEAR(last.cart_position_meters, 0.0, 1e-9);
    PENDULUM_CHECK_NEAR(std::abs(last.rod_angle_radians), kHangingRadians, 0.01);
}

// Total mechanical energy of cart and rod (kinetic plus gravity) from the true state.
double total_energy_joules(const CartPoleSimulator& simulator) {
    constexpr double kCouplingMass = kPendulumMassKilograms * kPendulumCentreOfMassMeters;
    constexpr double kTotalMass =
        kCartMassKilograms + kMotorReflectedMassKilograms + kPendulumMassKilograms;
    const double velocity = simulator.true_cart_velocity_meters_per_second();
    const double angle = simulator.true_rod_angle_radians();
    const double angular_velocity = simulator.true_rod_angular_velocity_radians_per_second();
    return 0.5 * kTotalMass * velocity * velocity +
           kCouplingMass * std::cos(angle) * velocity * angular_velocity +
           0.5 * kPendulumInertiaKilogramMetersSquared * angular_velocity * angular_velocity +
           kCouplingMass * kGravityMetersPerSecondSquared * std::cos(angle);
}

void test_free_swing_roughly_conserves_energy_and_decays_slowly() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(90.0)}};
    constexpr double kEnergyGapJoules =
        2.0 * kPendulumMassKilograms * kPendulumCentreOfMassMeters * kGravityMetersPerSecondSquared;
    const double start_energy = total_energy_joules(simulator);
    double largest_energy_gain_joules = 0.0;
    double largest_swing_degrees = 0.0;
    double energy_after_half_second = start_energy;
    run(simulator, 2.0, [&](const Telemetry& sample) {
        largest_swing_degrees = std::max(
            largest_swing_degrees, std::abs(180.0 - std::abs(degrees(sample.rod_angle_radians))));
        largest_energy_gain_joules =
            std::max(largest_energy_gain_joules, total_energy_joules(simulator) - start_energy);
        if (std::abs(simulator.elapsed_seconds() - 0.5) < 1e-6) {
            energy_after_half_second = total_energy_joules(simulator);
        }
    });
    // Only the small pivot friction drains energy: none is ever created.
    PENDULUM_CHECK(largest_energy_gain_joules < 1e-4 * kEnergyGapJoules);
    PENDULUM_CHECK(start_energy - energy_after_half_second < 0.1 * kEnergyGapJoules);
    PENDULUM_CHECK(start_energy - total_energy_joules(simulator) < 0.3 * kEnergyGapJoules);
    PENDULUM_CHECK(largest_swing_degrees > 60.0); // swings for a long time
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Idle);

    // Friction does bring it to rest within a minute.
    double last_ten_seconds_swing_degrees = 0.0;
    run(simulator, 58.0, [&](const Telemetry& sample) {
        if (simulator.elapsed_seconds() > 50.0) {
            last_ten_seconds_swing_degrees = std::max(
                last_ten_seconds_swing_degrees, std::abs(180.0 - std::abs(degrees(sample.rod_angle_radians))));
        }
    });
    PENDULUM_CHECK(last_ten_seconds_swing_degrees < 1.0);
}

void test_swing_up_from_hanging_is_caught_inside_the_rail() {
    CartPoleSimulator simulator;
    double peak_speed = 0.0;
    double peak_travel = 0.0;
    bool is_fault_seen = false;
    double caught_seconds = -1.0;
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::SwingUp);
    run(simulator, 10.0, [&](const Telemetry& sample) {
        peak_speed = std::max(peak_speed, std::abs(sample.cart_velocity_meters_per_second));
        peak_travel = std::max(peak_travel, std::abs(sample.cart_position_meters));
        is_fault_seen = is_fault_seen || simulator.fault().has_value();
        if (caught_seconds < 0.0 && simulator.mode() == PendulumMode::Stabilize) {
            caught_seconds = simulator.elapsed_seconds();
        }
    });
    PENDULUM_CHECK(!is_fault_seen);
    PENDULUM_CHECK(caught_seconds >= 4.0 && caught_seconds <= 9.0); // Dart: inInclusiveRange(4, 9)
    PENDULUM_CHECK(peak_speed <= kSwingMaximumSpeedMetersPerSecond);
    PENDULUM_CHECK(peak_travel <= 0.25);
    PENDULUM_CHECK(peak_travel < kRailHalfTravelMeters);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Stabilize);
    PENDULUM_CHECK(std::abs(degrees(simulator.telemetry().rod_angle_radians)) < 5.0);
}

void test_swing_up_is_caught_from_several_starts() {
    struct Start {
        double cart_fraction;
        double angle_degrees;
    };
    constexpr std::array<Start, 4> kStarts{
        Start{0.0, 178.0}, Start{0.4, 170.0}, Start{-0.3, 150.0}, Start{0.0, -178.0}};
    for (const Start& start : kStarts) {
        CartPoleSimulator simulator{{.cart_position_meters = start.cart_fraction * kRailHalfTravelMeters,
                                     .rod_angle_radians = radians(start.angle_degrees)}};
        const double caught_seconds =
            seconds_until_caught(simulator, make_command(CommandKind::SwingUp), 9.0);
        PENDULUM_CHECK(caught_seconds > 0.0);
        PENDULUM_CHECK(!simulator.fault().has_value());
        PENDULUM_CHECK(simulator.mode() == PendulumMode::Stabilize);
    }
}

void test_hold_upright_from_near_upright_stabilizes_and_holds() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(3.0)}};
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::HoldUpright)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Stabilize);
    double worst_degrees = 0.0;
    const Telemetry last = run(simulator, 10.0, [&](const Telemetry& sample) {
        worst_degrees = std::max(worst_degrees, std::abs(degrees(sample.rod_angle_radians)));
    });
    PENDULUM_CHECK(worst_degrees < 10.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Stabilize);
    PENDULUM_CHECK(!simulator.fault().has_value());
    PENDULUM_CHECK(std::abs(last.cart_position_meters) < 0.05);
}

void test_hold_upright_from_hanging_swings_up_then_holds() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::HoldUpright)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::SwingUp);
    double caught_seconds = -1.0;
    run(simulator, 20.0, [&](const Telemetry&) {
        if (caught_seconds < 0.0 && simulator.mode() == PendulumMode::Stabilize) {
            caught_seconds = simulator.elapsed_seconds();
        }
    });
    PENDULUM_CHECK(caught_seconds > 0.0);
    run(simulator, 8.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Stabilize);
}

void test_set_target_moves_the_balanced_cart_and_clamps() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(5.0), .mode = PendulumMode::Stabilize}};
    const double target_meters = 0.5 * kRailHalfTravelMeters;
    PENDULUM_CHECK(simulator.handle_command(set_target_command(target_meters)).is_accepted);
    double worst_degrees = 0.0;
    const Telemetry last = run(simulator, 6.0, [&](const Telemetry& sample) {
        worst_degrees = std::max(worst_degrees, std::abs(degrees(sample.rod_angle_radians)));
    });
    PENDULUM_CHECK_NEAR(last.cart_position_meters, target_meters, 0.05 * kRailHalfTravelMeters);
    PENDULUM_CHECK(worst_degrees < 10.0);

    PENDULUM_CHECK(simulator.handle_command(set_target_command(3.0 * kRailHalfTravelMeters)).is_accepted);
    PENDULUM_CHECK_NEAR(simulator.reported_target_meters(), kTargetLimitMeters, 1e-12);
    PENDULUM_CHECK(simulator.handle_command(set_target_command(-3.0 * kRailHalfTravelMeters)).is_accepted);
    PENDULUM_CHECK_NEAR(simulator.reported_target_meters(), -kTargetLimitMeters, 1e-12);
}

void test_set_target_is_rejected_while_swinging_up() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    const Ack ack = simulator.handle_command(set_target_command(0.2, 5));
    PENDULUM_CHECK(!ack.is_accepted);
    PENDULUM_CHECK(ack.id == 5);
    PENDULUM_CHECK(ack.reason == "not_stabilizing");
}

void test_emergency_stop_stops_the_cart_and_holds_until_idle() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.handle_command(drive_command(0.3)).is_accepted);
    run(simulator, 1.5, [&](const Telemetry&) {
        PENDULUM_CHECK(simulator.handle_command(drive_command(0.3)).is_accepted);
    });
    PENDULUM_CHECK(simulator.true_cart_velocity_meters_per_second() > 0.15);
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::EmergencyStop, 7)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::EmergencyStop);
    run(simulator, 1.0);
    PENDULUM_CHECK(std::abs(simulator.true_cart_velocity_meters_per_second()) < 0.01);
    const double stopped_position_meters = simulator.true_cart_position_meters();
    run(simulator, 1.0);
    PENDULUM_CHECK_NEAR(simulator.true_cart_position_meters(), stopped_position_meters, 0.005);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::EmergencyStop);

    for (const CommandKind kind : {CommandKind::SwingUp, CommandKind::HoldUpright}) {
        const Ack ack = simulator.handle_command(make_command(kind, 8));
        PENDULUM_CHECK(!ack.is_accepted);
        PENDULUM_CHECK(ack.reason == "not_idle");
    }
    PENDULUM_CHECK(!simulator.handle_command(set_target_command(0.1)).is_accepted);
    PENDULUM_CHECK(!simulator.handle_command(drive_command(0.1)).is_accepted);
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::Idle, 9)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Idle);
}

void test_emergency_stop_while_balancing_ends_the_balance() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(2.0), .mode = PendulumMode::Stabilize}};
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::EmergencyStop)).is_accepted);
    run(simulator, 1.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::EmergencyStop);
}

void test_drive_moves_clamps_and_the_dead_man_stops_it() {
    CartPoleSimulator simulator;
    const Ack ack = simulator.handle_command(drive_command(1.0, 3)); // above the 0.3 m/s limit
    PENDULUM_CHECK(ack.is_accepted);
    double peak_speed = 0.0;
    run(simulator, 1.5, [&](const Telemetry& sample) {
        PENDULUM_CHECK(simulator.handle_command(drive_command(1.0)).is_accepted);
        peak_speed = std::max(peak_speed, sample.cart_velocity_meters_per_second);
    });
    PENDULUM_CHECK(peak_speed > 0.2);
    PENDULUM_CHECK(peak_speed <= kDriveMaximumSpeedMetersPerSecond + 0.03);
    PENDULUM_CHECK(simulator.true_cart_position_meters() > 0.1);

    // No new drive line: after 300 ms it ramps to zero and holds the position.
    run(simulator, 2.0);
    PENDULUM_CHECK(std::abs(simulator.true_cart_velocity_meters_per_second()) < 0.01);
    const double held_position_meters = simulator.true_cart_position_meters();
    run(simulator, 2.0);
    PENDULUM_CHECK_NEAR(simulator.true_cart_position_meters(), held_position_meters, 0.005);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Idle);

    // Negative drive goes left.
    PENDULUM_CHECK(simulator.handle_command(drive_command(-0.2)).is_accepted);
    const double before_meters = simulator.true_cart_position_meters();
    run(simulator, 0.25, [&](const Telemetry&) {
        PENDULUM_CHECK(simulator.handle_command(drive_command(-0.2)).is_accepted);
    });
    PENDULUM_CHECK(simulator.true_cart_position_meters() < before_meters);
}

void test_drive_is_rejected_outside_idle() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    const Ack ack = simulator.handle_command(drive_command(0.1, 4));
    PENDULUM_CHECK(!ack.is_accepted);
    PENDULUM_CHECK(ack.reason == "not_idle");

    CartPoleSimulator stabilizing{{.rod_angle_radians = radians(1.0), .mode = PendulumMode::Stabilize}};
    PENDULUM_CHECK(!stabilizing.handle_command(drive_command(0.1)).is_accepted);

    CartPoleSimulator idle;
    PENDULUM_CHECK(
        !idle.handle_command(drive_command(std::numeric_limits<double>::quiet_NaN())).is_accepted);
}

void test_idle_jog_moves_the_cart_with_the_rod_hanging() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.handle_command(set_target_command(0.2)).is_accepted);
    PENDULUM_CHECK_NEAR(simulator.reported_target_meters(), 0.2, 1e-12);
    run(simulator, 6.0);
    PENDULUM_CHECK_NEAR(simulator.telemetry().cart_position_meters, 0.2, 0.02);
    PENDULUM_CHECK(std::abs(180.0 - std::abs(degrees(simulator.telemetry().rod_angle_radians))) < 20.0);
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::Idle)).is_accepted);
    PENDULUM_CHECK_NEAR(simulator.reported_target_meters(), simulator.telemetry().cart_position_meters,
                        1e-12);
}

void test_heartbeat_loss_stops_motion_only_after_a_heartbeat_was_seen() {
    // Silence from the start: no watchdog (nothing was ever armed).
    CartPoleSimulator silent;
    PENDULUM_CHECK(silent.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    run(silent, 2.0);
    PENDULUM_CHECK(silent.mode() == PendulumMode::SwingUp);

    // Regular heartbeats keep it going.
    CartPoleSimulator alive;
    alive.notify_heartbeat();
    PENDULUM_CHECK(alive.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    int tick_count{0};
    run(alive, 3.0, [&](const Telemetry&) {
        if (++tick_count % 10 == 0) { // every 0.2 s
            alive.notify_heartbeat();
        }
    });
    PENDULUM_CHECK(alive.mode() == PendulumMode::SwingUp || alive.mode() == PendulumMode::Stabilize);

    // Heartbeats stop: swing-up ends in idle, driver off.
    CartPoleSimulator lost;
    lost.notify_heartbeat();
    PENDULUM_CHECK(lost.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    run(lost, kHeartbeatTimeoutSeconds - 0.2);
    PENDULUM_CHECK(lost.mode() == PendulumMode::SwingUp);
    run(lost, 0.6);
    PENDULUM_CHECK(lost.mode() == PendulumMode::Idle);
}

void test_set_controller_accepts_lqr_and_manual_but_rejects_rl() {
    CartPoleSimulator simulator;
    PENDULUM_CHECK(simulator.controller() == ControllerKind::Lqr);
    const Ack rejected = simulator.handle_command(set_controller_command(ControllerKind::Rl, 11));
    PENDULUM_CHECK(!rejected.is_accepted);
    PENDULUM_CHECK(rejected.id == 11);
    PENDULUM_CHECK(rejected.reason == "RL policy not available in simulation");
    PENDULUM_CHECK(simulator.controller() == ControllerKind::Lqr);

    PENDULUM_CHECK(simulator.handle_command(set_controller_command(ControllerKind::Manual)).is_accepted);
    PENDULUM_CHECK(simulator.controller() == ControllerKind::Manual);
    PENDULUM_CHECK(simulator.handle_command(set_controller_command(ControllerKind::Lqr)).is_accepted);
    PENDULUM_CHECK(simulator.controller() == ControllerKind::Lqr);

    // A running rig keeps its balancer: no switching outside idle.
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    const Ack busy = simulator.handle_command(set_controller_command(ControllerKind::Manual, 12));
    PENDULUM_CHECK(!busy.is_accepted);
    PENDULUM_CHECK(busy.reason == "not_idle");
    PENDULUM_CHECK(simulator.controller() == ControllerKind::Lqr);
}

void test_manual_controller_never_balances_but_still_jogs_and_drives() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(3.0)}};
    PENDULUM_CHECK(simulator.handle_command(set_controller_command(ControllerKind::Manual)).is_accepted);
    for (const CommandKind kind : {CommandKind::HoldUpright, CommandKind::SwingUp}) {
        const Ack ack = simulator.handle_command(make_command(kind, 2));
        PENDULUM_CHECK(!ack.is_accepted);
        PENDULUM_CHECK(ack.reason == "manual_controller");
    }
    run(simulator, 1.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Idle); // nothing balances the rod

    PENDULUM_CHECK(simulator.handle_command(set_target_command(0.15)).is_accepted);
    run(simulator, 6.0);
    PENDULUM_CHECK_NEAR(simulator.telemetry().cart_position_meters, 0.15, 0.02);
    PENDULUM_CHECK(simulator.handle_command(drive_command(0.1)).is_accepted);
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::EmergencyStop)).is_accepted);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::EmergencyStop);
}

void test_rod_falling_while_stabilizing_raises_a_fault_until_idle() {
    CartPoleSimulator simulator{{.rod_angle_radians = radians(50.0), .mode = PendulumMode::Stabilize}};
    run(simulator, 1.0);
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Fault);
    PENDULUM_CHECK(simulator.fault() == "rod_fell");
    PENDULUM_CHECK(!simulator.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    PENDULUM_CHECK(simulator.handle_command(make_command(CommandKind::Idle)).is_accepted);
    PENDULUM_CHECK(!simulator.fault().has_value());
}

void test_rail_end_stops_the_cart_and_reports_the_limit_switch() {
    CartPoleSimulator simulator{{.cart_position_meters = 0.99 * kRailHalfTravelMeters,
                                 .rod_angle_radians = radians(30.0),
                                 .mode = PendulumMode::Stabilize}};
    std::optional<double> position_at_first_fault_meters;
    run(simulator, 4.0, [&](const Telemetry& sample) {
        if (!position_at_first_fault_meters && simulator.mode() == PendulumMode::Fault) {
            position_at_first_fault_meters = sample.cart_position_meters;
        }
    });
    PENDULUM_CHECK(simulator.mode() == PendulumMode::Fault);
    PENDULUM_CHECK(simulator.fault() == "limit_switch_right");
    PENDULUM_CHECK(position_at_first_fault_meters.has_value());
    if (position_at_first_fault_meters) {
        PENDULUM_CHECK_NEAR(*position_at_first_fault_meters, kLimitSwitchPositionMeters,
                            0.0015 * kRailHalfTravelMeters);
    }
}

void test_telemetry_is_quantised_wrapped_and_finite() {
    CartPoleSimulator simulator{{.cart_position_meters = 0.2 * kRailHalfTravelMeters,
                                 .rod_angle_radians = radians(90.3)}};
    PENDULUM_CHECK(simulator.handle_command(set_target_command(0.5 * kRailHalfTravelMeters)).is_accepted);
    bool is_intermediate_seen = false;
    run(simulator, 3.0, [&](const Telemetry& sample) {
        const double position_counts = sample.cart_position_meters / kCartMetersPerEncoderCount;
        PENDULUM_CHECK_NEAR(position_counts, std::round(position_counts), 1e-6);
        const double angle_counts =
            degrees(sample.rod_angle_radians) / (360.0 / kRodEncoderCountsPerRevolution);
        PENDULUM_CHECK_NEAR(angle_counts, std::round(angle_counts), 1e-6);
        PENDULUM_CHECK(std::isfinite(sample.cart_velocity_meters_per_second));
        PENDULUM_CHECK(std::isfinite(sample.rod_angular_velocity_radians_per_second));
        PENDULUM_CHECK(sample.rod_angle_radians >= -std::numbers::pi &&
                       sample.rod_angle_radians <= std::numbers::pi);
        is_intermediate_seen = is_intermediate_seen || (sample.cart_position_meters > 0.25 * kRailHalfTravelMeters &&
                                                        sample.cart_position_meters < 0.45 * kRailHalfTravelMeters);
    });
    PENDULUM_CHECK(is_intermediate_seen);
    PENDULUM_CHECK_NEAR(std::abs(CartPoleSimulator{}.telemetry().rod_angle_radians), radians(178.0), 0.01);
}

void test_time_tracks_irregular_steps_and_ignores_bad_steps() {
    CartPoleSimulator simulator;
    double wall_seconds{0.0};
    for (int index = 0; index < 400; ++index) {
        const double delta = 0.011 + 0.017 * ((index * 7) % 5) / 4.0;
        wall_seconds += delta;
        simulator.advance(delta);
    }
    PENDULUM_CHECK_NEAR(simulator.elapsed_seconds(), wall_seconds, 0.001);

    CartPoleSimulator guarded;
    guarded.advance(std::numeric_limits<double>::quiet_NaN());
    guarded.advance(std::numeric_limits<double>::infinity());
    guarded.advance(-1.0);
    PENDULUM_CHECK_NEAR(guarded.elapsed_seconds(), 0.0, 1e-12);
    guarded.advance(100.0); // catch-up is capped at one second
    PENDULUM_CHECK_NEAR(guarded.elapsed_seconds(), kMaximumCatchUpSeconds, 0.0015);
}

void test_simulation_is_deterministic() {
    CartPoleSimulator first;
    CartPoleSimulator second;
    PENDULUM_CHECK(first.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    PENDULUM_CHECK(second.handle_command(make_command(CommandKind::SwingUp)).is_accepted);
    run(first, 6.0);
    run(second, 6.0);
    PENDULUM_CHECK(first.true_rod_angle_radians() == second.true_rod_angle_radians());
    PENDULUM_CHECK(first.true_cart_position_meters() == second.true_cart_position_meters());
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("rig constants", test_rig_constants_match_the_dart_model);
    run_test("hanging rest", test_hanging_rod_at_rest_stays_at_rest);
    run_test("free swing energy", test_free_swing_roughly_conserves_energy_and_decays_slowly);
    run_test("swing-up from hanging", test_swing_up_from_hanging_is_caught_inside_the_rail);
    run_test("swing-up several starts", test_swing_up_is_caught_from_several_starts);
    run_test("hold upright near upright", test_hold_upright_from_near_upright_stabilizes_and_holds);
    run_test("hold upright from hanging", test_hold_upright_from_hanging_swings_up_then_holds);
    run_test("set target", test_set_target_moves_the_balanced_cart_and_clamps);
    run_test("set target while swinging", test_set_target_is_rejected_while_swinging_up);
    run_test("emergency stop", test_emergency_stop_stops_the_cart_and_holds_until_idle);
    run_test("emergency stop balancing", test_emergency_stop_while_balancing_ends_the_balance);
    run_test("drive and dead man", test_drive_moves_clamps_and_the_dead_man_stops_it);
    run_test("drive rejected", test_drive_is_rejected_outside_idle);
    run_test("idle jog", test_idle_jog_moves_the_cart_with_the_rod_hanging);
    run_test("heartbeat watchdog", test_heartbeat_loss_stops_motion_only_after_a_heartbeat_was_seen);
    run_test("set controller", test_set_controller_accepts_lqr_and_manual_but_rejects_rl);
    run_test("manual controller", test_manual_controller_never_balances_but_still_jogs_and_drives);
    run_test("rod fell", test_rod_falling_while_stabilizing_raises_a_fault_until_idle);
    run_test("rail end", test_rail_end_stops_the_cart_and_reports_the_limit_switch);
    run_test("telemetry", test_telemetry_is_quantised_wrapped_and_finite);
    run_test("time steps", test_time_tracks_irregular_steps_and_ignores_bad_steps);
    run_test("determinism", test_simulation_is_deterministic);
    return pendulum::gui::testing::finish_tests();
}

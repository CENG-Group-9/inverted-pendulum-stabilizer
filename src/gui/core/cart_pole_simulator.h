#pragma once
#include <array>
#include <numbers>
#include <optional>
#include <string>

#include "core/device_line.h"
#include "core/protocol.h"

namespace pendulum::gui {
inline constexpr double kHangingRodAngleRadians = 178.0 * std::numbers::pi / 180.0;

struct SimulatorInitialState {
    double cart_position_meters{0.0};
    double rod_angle_radians{kHangingRodAngleRadians}; // continuous, 0 is upright
    PendulumMode mode{PendulumMode::Idle};
};

// Display-free cart-pole model that imitates the firmware's modes, controllers and acks; a port
// of the mobile app's cart_pole_simulator.dart. Advance it with advance(); no clock inside.
class CartPoleSimulator {
  public:
    explicit CartPoleSimulator(const SimulatorInitialState& initial_state = {});

    // Moves simulated time on in fixed 1 ms steps; the remainder is carried to the next call.
    void advance(double delta_seconds);

    // Applies a command at the current simulated time and returns the device's ack.
    [[nodiscard]] Ack handle_command(const Command& command);

    // Any heartbeat arms the watchdog; later silence for kHeartbeatTimeoutSeconds stops motion.
    void notify_heartbeat();

    // What the device reports: encoder-quantised position and angle, filtered velocities.
    [[nodiscard]] Telemetry telemetry() const;
    [[nodiscard]] PendulumMode mode() const { return mode_; }
    [[nodiscard]] const std::optional<std::string>& fault() const { return fault_; }
    [[nodiscard]] ControllerKind controller() const { return controller_; }
    // Whole number of integration steps.
    [[nodiscard]] double elapsed_seconds() const;
    // The target the firmware would report (catch target, jog target, else the cart position).
    [[nodiscard]] double reported_target_meters() const;

    // True (unquantised) state, for tests.
    [[nodiscard]] double true_cart_position_meters() const { return cart_position_meters_; }
    [[nodiscard]] double true_cart_velocity_meters_per_second() const {
        return cart_velocity_meters_per_second_;
    }
    [[nodiscard]] double true_rod_angle_radians() const { return rod_angle_radians_; }
    [[nodiscard]] double true_rod_angular_velocity_radians_per_second() const {
        return rod_angular_velocity_radians_per_second_;
    }

  private:
    using Observer = std::array<double, 5>;

    [[nodiscard]] double measured_angle_degrees_absolute() const;
    [[nodiscard]] bool is_idle_driver_active() const { return is_jog_active_ || is_drive_active_; }
    [[nodiscard]] bool is_observer_active() const { return mode_ == PendulumMode::Stabilize; }
    [[nodiscard]] double reported_cart_velocity() const;
    [[nodiscard]] double reported_angular_velocity() const;

    [[nodiscard]] static double quantise_rod_angle(double angle_radians);
    [[nodiscard]] static double quantise_cart_position(double position_meters);

    void begin_swing_up(bool is_centring);
    void enter_stabilize(double target_meters);
    void enter_idle();
    [[nodiscard]] Ack handle_set_controller(const Command& command);
    [[nodiscard]] Ack handle_drive(const Command& command);
    [[nodiscard]] Ack handle_set_target(const Command& command);
    [[nodiscard]] Ack handle_hold_upright(const Command& command);
    [[nodiscard]] static Ack accept(const Command& command);
    [[nodiscard]] static Ack reject(const Command& command, const std::string& reason);

    void integrate();
    void sense();
    void enforce_heartbeat_watchdog();
    void update_mode_transitions();
    void update_observer();
    void count_bottom_crossings();
    void update_centring();
    [[nodiscard]] bool can_catch(double angle_degrees_absolute) const;
    [[nodiscard]] double rod_energy_error() const;

    [[nodiscard]] double commanded_voltage();
    [[nodiscard]] double voltage_for_force(double force_newtons) const;
    [[nodiscard]] double stabilizer_voltage();
    [[nodiscard]] double swing_up_force();
    [[nodiscard]] double friction_compensation(double wanted_acceleration) const;
    [[nodiscard]] double position_control_force(double target_meters) const;
    [[nodiscard]] double drive_force();
    [[nodiscard]] double force_for_acceleration(double acceleration) const;
    [[nodiscard]] static double limit_voltage(double volts);
    [[nodiscard]] double slew_voltage(double wanted_volts);
    void advance_dynamics(double drive_force_newtons, double extra_damping);
    void check_rail_limits();
    void hit_limit(double limit_meters, const char* fault_name);

    // True cart state; the controllers and telemetry only see the Hall-encoder count.
    double cart_position_meters_;
    double measured_cart_position_meters_{0.0};
    double cart_velocity_meters_per_second_{0.0};
    double previous_measured_cart_position_meters_{0.0};
    double estimated_cart_velocity_meters_per_second_{0.0};
    // Continuous (unwrapped) rod angle, 0 is upright.
    double rod_angle_radians_;
    double rod_angular_velocity_radians_per_second_{0.0};
    double measured_angle_radians_{0.0};
    double previous_measured_angle_radians_{0.0};
    double estimated_angular_velocity_radians_per_second_{0.0};
    // Kalman state: position, velocity, wrapped angle, angular velocity, cart voltage disturbance.
    Observer observer_state_{};
    double applied_voltage_volts_{0.0};
    double slewed_voltage_volts_{0.0};
    double target_meters_{0.0};
    double ramped_target_meters_{0.0};
    long long step_count_{0};
    double pending_seconds_{0.0};
    double kick_direction_{1.0};
    // Swing-up may not catch until the rod has been below horizontal once.
    bool is_catch_armed_{true};
    // Swing-up from upright regulates the rod energy low first, no loop over the top.
    bool is_low_energy_phase_{false};
    int bottom_crossings_{0};
    double previous_hanging_offset_sign_{0.0};
    // Hold upright from hanging: the cart goes to 0 gently first.
    bool is_centring_{false};
    double centred_seconds_{0.0};
    // Idle jog: set_target while idle moves the cart gently with the rod hanging free.
    bool is_jog_active_{false};
    // Idle direct drive: without a new drive line for 300 ms it ramps to 0 and holds.
    bool is_drive_active_{false};
    bool is_drive_holding_{false};
    double drive_commanded_velocity_meters_per_second_{0.0};
    double drive_ramped_velocity_meters_per_second_{0.0};
    double last_drive_command_seconds_{0.0};
    double drive_hold_position_meters_{0.0};
    std::optional<double> last_heartbeat_seconds_;
    PendulumMode mode_;
    ControllerKind controller_{ControllerKind::Lqr};
    std::optional<std::string> fault_;
};
} // namespace pendulum::gui

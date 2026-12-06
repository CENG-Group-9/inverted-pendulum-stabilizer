#include "control_core.h"


#include <cmath>

// ==== ControlCore ====

namespace {

// Bu duty oranının altı "motor duruyor" sayılır
constexpr float kIdleDutyRatio{0.01F};

} // namespace

namespace pendulum::firmware {

ControlCore::ControlCore(const ControlCoreConfig& config, IController& controller)
    : cart_tracker_{config.cart_counts_per_revolution, config.cart_direction_sign},
      pendulum_tracker_{config.pendulum_counts_per_revolution, config.pendulum_direction_sign,
                        config.pendulum_index_angle_radians},
      safety_monitor_{config.safety_limits},
      supervisor_{config.supervisor_limits},
      controller_{controller} {}

ControlOutputs ControlCore::step(const ControlInputs& inputs) {
    // Hata temizleme: araba elle ortaya alındı varsayılır, konum sıfırı yenilenir
    if (inputs.command == OperatorCommand::ClearFault && supervisor_.mode() == ControlMode::Faulted) {
        safety_monitor_.reset();
        cart_tracker_.rezero();
        controller_.reset();
    }

    const ShaftState cart_state{cart_tracker_.update(inputs.cart_raw_count, inputs.elapsed_seconds)};
    const PendulumState pendulum_state{
        pendulum_tracker_.update(inputs.pendulum_raw_count, inputs.pendulum_index, inputs.elapsed_seconds)};

    // Operatör zaman aşımı sadece motor sürülürken geçerlidir: çalışmıyorken, motor duruyorken
    // ya da operatörden komut geldikçe sayaç beslenir
    const bool is_motor_idle{!(std::abs(inputs.applied_duty_ratio) >= kIdleDutyRatio)};
    if (supervisor_.mode() != ControlMode::Running || is_motor_idle || inputs.command != OperatorCommand::None) {
        safety_monitor_.feed_command_watchdog();
    }

    const SafetyFault safety_fault{safety_monitor_.evaluate(
        SafetyInput{cart_state.position_radians, cart_state.speed_radians_per_second, inputs.applied_duty_ratio,
                    pendulum_state.index_error_counts},
        inputs.elapsed_seconds)};

    const ControlMode previous_mode{supervisor_.mode()};
    const SupervisorDecision decision{supervisor_.update(SupervisorInput{
        inputs.command, pendulum_state.is_angle_known, pendulum_state.angle_radians, safety_fault,
        inputs.has_loop_overrun, inputs.has_sensor_failure})};

    const PlantState plant_state{cart_state.position_radians, cart_state.speed_radians_per_second,
                                 pendulum_state.angle_radians, pendulum_state.speed_radians_per_second};

    // Her başlatmada denetleyici temiz durumdan başlar
    if (decision.mode == ControlMode::Running && previous_mode != ControlMode::Running) {
        controller_.reset();
    }

    const bool is_running{decision.mode == ControlMode::Running};
    // Yön ve hız komutları sadece çalışırken denetleyiciye iletilir
    if (is_running) {
        controller_.advance_time(inputs.elapsed_seconds);
        controller_.on_operator_command(inputs.command);
    }
    return ControlOutputs{is_running,
                          is_running ? controller_.compute_duty_ratio(plant_state) : 0.0F,
                          controller_.speed_setting_ratio(),
                          decision.mode,
                          decision.fault,
                          safety_fault,
                          decision.start_rejection,
                          plant_state,
                          pendulum_state.is_angle_known,
                          pendulum_state.index_error_counts};
}

} // namespace pendulum::firmware

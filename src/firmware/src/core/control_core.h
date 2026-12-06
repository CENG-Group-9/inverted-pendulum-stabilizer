#pragma once

#include <cstdint>

#include "core/control_supervisor.h"
#include "core/i_controller.h"
#include "core/pendulum_angle_tracker.h"
#include "core/safety_monitor.h"
#include "core/shaft_tracker.h"

namespace pendulum::firmware {

struct ControlCoreConfig {
    std::int32_t cart_counts_per_revolution;
    std::int32_t cart_direction_sign;
    std::int32_t pendulum_counts_per_revolution;
    std::int32_t pendulum_direction_sign;
    float pendulum_index_angle_radians;
    SafetyLimits safety_limits;
    SupervisorLimits supervisor_limits;
};

// Bir kontrol adımının tüm girdileri; donanım okumaları döngü tarafından doldurulur
struct ControlInputs {
    std::int32_t cart_raw_count;
    std::int32_t pendulum_raw_count;
    IndexReading pendulum_index;
    // Sürücüye şu an uygulanan duty (rampa sonrası)
    float applied_duty_ratio;
    OperatorCommand command;
    bool has_loop_overrun;
    bool has_sensor_failure;
    float elapsed_seconds;
};

// Bir kontrol adımının sonucu; motor yalnızca motor_enabled true iken çalıştırılır
struct ControlOutputs {
    bool motor_enabled;
    float target_duty_ratio;
    // Operatörün seçtiği hız seviyesi (manuel profilde)
    float speed_setting_ratio;
    ControlMode mode;
    ControlFault fault;
    SafetyFault safety_fault;
    StartRejection start_rejection;
    PlantState plant_state;
    bool is_pendulum_angle_known;
    std::int32_t index_error_counts;
};

// Ölçüm, güvenlik, denetçi ve denetleyiciyi birleştiren saf mantık; donanım bilmez
class ControlCore final {
public:
    ControlCore(const ControlCoreConfig& config, IController& controller);

    [[nodiscard]] ControlOutputs step(const ControlInputs& inputs);

private:
    ShaftTracker cart_tracker_;
    PendulumAngleTracker pendulum_tracker_;
    SafetyMonitor safety_monitor_;
    ControlSupervisor supervisor_;
    IController& controller_;
};

} // namespace pendulum::firmware

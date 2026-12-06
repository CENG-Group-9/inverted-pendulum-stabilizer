#pragma once

#include "core/safety_monitor.h"

namespace pendulum::firmware {

enum class OperatorCommand {
    None,
    // Operatörün (GUI ya da konsol) hâlâ bağlı olduğunu bildirir
    Heartbeat,
    Start,
    Stop,
    ClearFault,
    // Manuel profil: yön ve hız komutları
    JogRight,
    JogLeft,
    SpeedUp,
    SpeedDown,
};

enum class ControlMode {
    Disarmed,
    Running,
    Faulted,
};

enum class ControlFault {
    None,
    Safety,
    PendulumFell,
    LoopOverrun,
    SensorFailure,
};

enum class StartRejection {
    None,
    SensorsNotCalibrated,
    AngleUnknown,
    OutsideStartWindow,
};

struct SupervisorLimits {
    // Başlatmak için sarkaç dik yukarıdan en fazla bu kadar sapmış olabilir
    float start_window_radians;
    // Çalışırken bu sapma aşılırsa sarkaç düştü kabul edilir
    float fall_limit_radians;
    // Sensör sıfırları ölçülüp doğrulanmadan hiçbir zaman başlatılmaz
    bool are_sensors_calibrated;
    // false ise (motor testi) sarkaç koşulları aranmaz; denge profilinde true olmalıdır
    bool is_pendulum_required{true};
};

struct SupervisorInput {
    OperatorCommand command;
    bool is_angle_known;
    float pendulum_angle_radians;
    SafetyFault safety_fault;
    bool has_loop_overrun;
    bool has_sensor_failure;
};

struct SupervisorDecision {
    ControlMode mode;
    ControlFault fault;
    StartRejection start_rejection;
};

// Çalışma modunu yönetir: motor yalnız Running modunda ve tüm koşullar sağlanırken çalışır
class ControlSupervisor final {
public:
    explicit ControlSupervisor(const SupervisorLimits& limits);

    [[nodiscard]] SupervisorDecision update(const SupervisorInput& input);

    [[nodiscard]] ControlMode mode() const;
    [[nodiscard]] ControlFault fault() const;

private:
    [[nodiscard]] StartRejection check_start_conditions(const SupervisorInput& input) const;
    void enter_fault(ControlFault fault);

    SupervisorLimits limits_;
    ControlMode mode_{ControlMode::Disarmed};
    ControlFault fault_{ControlFault::None};
};

[[nodiscard]] const char* to_string(ControlMode mode);
[[nodiscard]] const char* to_string(ControlFault fault);
[[nodiscard]] const char* to_string(StartRejection rejection);

} // namespace pendulum::firmware

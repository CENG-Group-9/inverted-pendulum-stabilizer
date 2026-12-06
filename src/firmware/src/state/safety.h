#pragma once

#include <cstdint>

// ==== SafetyMonitor ====

namespace pendulum::firmware {

enum class SafetyFault {
    None,
    InvalidMeasurement,
    PositionLimit,
    Overspeed,
    StallOrEncoderFailure,
    CommandTimeout,
    EncoderCountLoss,
};

struct SafetyLimits {
    // Başlangıç konumuna göre izin verilen mutlak konum
    float max_position_radians;
    float max_speed_radians_per_second;
    // Bu duty'nin üstünde mil dönmüyorsa motor sıkışmış ya da encoder bozuk sayılır
    float stall_duty_ratio_threshold;
    float stall_speed_radians_per_second;
    float stall_timeout_seconds;
    // Bu süre boyunca yeni komut gelmezse motor kesilir
    float command_timeout_seconds;
    // İki Z darbesi arasında kabul edilen en fazla sayım sapması
    std::int32_t max_index_error_counts{2};
};

struct SafetyInput {
    float position_radians;
    float speed_radians_per_second;
    float applied_duty_ratio;
    // Sarkaç encoder'ının Z kontrolünden gelen sapma; Z yoksa 0
    std::int32_t index_error_counts{0};
};

// Güvenlik kararlarını verir; ilk hata kilitlenir ve reset() ile temizlenir
class SafetyMonitor final {
public:
    explicit SafetyMonitor(const SafetyLimits& limits);

    // Yeni geçerli komut geldiğini bildirir
    void feed_command_watchdog();

    // Ölçümü değerlendirir ve (kilitli) hata durumunu döndürür
    [[nodiscard]] SafetyFault evaluate(const SafetyInput& input, float elapsed_seconds);

    [[nodiscard]] SafetyFault fault() const;
    [[nodiscard]] bool has_fault() const;
    void reset();

private:
    SafetyLimits limits_;
    SafetyFault fault_{SafetyFault::None};
    float seconds_since_command_{0.0F};
    float seconds_stalled_{0.0F};
};

[[nodiscard]] const char* to_string(SafetyFault fault);

} // namespace pendulum::firmware

// ==== ControlSupervisor ====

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

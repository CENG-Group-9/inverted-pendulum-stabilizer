#pragma once

#include <cstdint>

namespace pendulum::firmware {

// Motor Controller'ın sürücüye uygulayacağı karar
struct MotorCommand {
    bool is_enabled;
    float target_duty_ratio;
};

// State stream'den gelen komutu bekçi (watchdog) ile süzer; donanım bilmez.
// Belirli süre yeni örnek gelmezse ya da örnek geçersizse motor kapatılır.
class MotorCommandGate final {
public:
    explicit MotorCommandGate(float sample_timeout_seconds);

    // Yeni bir state örneği geldi
    [[nodiscard]] MotorCommand on_sample(bool is_motor_enabled, float target_duty_ratio);

    // Örnek gelmeden geçen süreyi bildirir; zaman aşımında motor kapalı komutu döner
    [[nodiscard]] MotorCommand on_elapsed(float elapsed_seconds);

    // Son örnekten beri zaman aşımı oldu mu
    [[nodiscard]] bool has_timed_out() const;

private:
    float sample_timeout_seconds_;
    float seconds_since_sample_{0.0F};
    // İlk örnek gelene kadar motor kapalıdır
    bool has_sample_{false};
    MotorCommand last_command_{false, 0.0F};
};

} // namespace pendulum::firmware

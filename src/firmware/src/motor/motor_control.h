#pragma once

#include <cstdint>

// ==== DutyLimiter ====

namespace pendulum::firmware {

struct DutyLimits {
    // Duty oranının mutlak üst sınırı, 0.0 ile 1.0 arası
    float max_duty_ratio;
    // Duty'nin saniyede en fazla ne kadar değişebileceği
    float max_duty_change_per_second;
};

// Hedef duty'yi sınırlar ve eğimli (rampalı) değiştirir; donanımdan bağımsızdır
class DutyLimiter final {
public:
    explicit DutyLimiter(const DutyLimits& limits);

    // Geçersiz sayı sıfıra, aralık dışı değer sınıra çekilir
    void set_target(float target_duty_ratio);

    // Duty'yi hedefe doğru izin verilen adım kadar ilerletir ve yeni değeri döndürür
    [[nodiscard]] float step(float elapsed_seconds);

    // Rampa beklemeden hedef ve mevcut duty'yi sıfırlar
    void reset();

    [[nodiscard]] float current_duty_ratio() const;
    [[nodiscard]] float target_duty_ratio() const;

private:
    DutyLimits limits_;
    float target_duty_ratio_{0.0F};
    float current_duty_ratio_{0.0F};
};

} // namespace pendulum::firmware

// ==== MotorCommandGate ====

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

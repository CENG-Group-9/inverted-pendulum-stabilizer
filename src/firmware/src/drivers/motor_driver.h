#pragma once

#include "driver/gpio.h"
#include "core/duty_limiter.h"

namespace pendulum::firmware {

struct MotorDriverPins {
    gpio_num_t forward_drive;
    gpio_num_t reverse_drive;
    gpio_num_t forward_enable;
    gpio_num_t reverse_enable;
};

// BTS7960 sürücüsünü sürer; oluşturulduğunda sürücü kapalı ve duty sıfırdır
class MotorDriver final {
public:
    MotorDriver(const MotorDriverPins& pins, const DutyLimits& limits);

    // Sürücüyü sıfır duty'den açar
    void enable();
    // Rampa beklemeden duty'yi sıfırlar ve sürücüyü keser
    void disable();

    // -1.0 tam geri, 0.0 dur, +1.0 tam ileri; sınırlar DutyLimits ile uygulanır
    void set_target_duty_ratio(float target_duty_ratio);

    // Periyodik çağrılmalıdır; duty'yi hedefe izin verilen eğimle yaklaştırır
    void update(float elapsed_seconds);

    [[nodiscard]] bool is_enabled() const;

    // Sürücüye şu an uygulanan duty oranı
    [[nodiscard]] float applied_duty_ratio() const;

private:
    void apply_duty_ratio(float duty_ratio);

    MotorDriverPins pins_;
    DutyLimiter duty_limiter_;
    bool is_enabled_{false};
};

} // namespace pendulum::firmware

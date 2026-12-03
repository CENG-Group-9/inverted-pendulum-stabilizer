#pragma once

#include "driver/gpio.h"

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
    explicit MotorDriver(const MotorDriverPins& pins);

    void enable();
    void disable();

    // -1.0 tam geri, 0.0 dur, +1.0 tam ileri; aralık dışı değerler kırpılır
    void set_duty_ratio(float duty_ratio);

private:
    MotorDriverPins pins_;
};

} // namespace pendulum::firmware

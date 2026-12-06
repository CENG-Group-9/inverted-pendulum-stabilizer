#include "motor_command.h"

#include <cmath>

namespace pendulum::firmware {

namespace {

constexpr MotorCommand kMotorOff{false, 0.0F};

} // namespace

MotorCommandGate::MotorCommandGate(float sample_timeout_seconds) : sample_timeout_seconds_{sample_timeout_seconds} {}

MotorCommand MotorCommandGate::on_sample(bool is_motor_enabled, float target_duty_ratio) {
    has_sample_ = true;
    seconds_since_sample_ = 0.0F;
    // Geçersiz sayı gelirse güvenli taraf motoru kapatmaktır
    if (!is_motor_enabled || !std::isfinite(target_duty_ratio)) {
        last_command_ = kMotorOff;
    } else {
        last_command_ = MotorCommand{true, target_duty_ratio};
    }
    return last_command_;
}

MotorCommand MotorCommandGate::on_elapsed(float elapsed_seconds) {
    if (std::isfinite(elapsed_seconds) && elapsed_seconds > 0.0F) {
        seconds_since_sample_ += elapsed_seconds;
    }
    if (has_timed_out()) {
        last_command_ = kMotorOff;
    }
    return last_command_;
}

bool MotorCommandGate::has_timed_out() const {
    return !has_sample_ || !(seconds_since_sample_ <= sample_timeout_seconds_);
}

} // namespace pendulum::firmware

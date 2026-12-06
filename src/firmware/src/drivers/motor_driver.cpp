#include "drivers/motor_driver.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "driver/ledc.h"
#include "esp_err.h"

namespace pendulum::firmware {

namespace {

// ESP32-S3'te LEDC sadece low speed modunu destekler
constexpr ledc_mode_t kSpeedMode{LEDC_LOW_SPEED_MODE};
constexpr ledc_timer_t kTimer{LEDC_TIMER_0};
constexpr ledc_timer_bit_t kResolution{LEDC_TIMER_10_BIT};
// 20 kHz duyulamaz, BTS7960 sınırı olan 25 kHz'in altındadır
constexpr std::uint32_t kFrequencyHertz{20000};
constexpr std::uint32_t kMaxDuty{(1U << static_cast<std::uint32_t>(kResolution)) - 1U};
constexpr ledc_channel_t kForwardChannel{LEDC_CHANNEL_0};
constexpr ledc_channel_t kReverseChannel{LEDC_CHANNEL_1};

void configure_enable_pin(gpio_num_t pin) {
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << static_cast<std::uint32_t>(pin);
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&config));
    // Sürücü kapalı başlar; pull-down direnci açılıştaki kısa belirsizliği kapatır
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
}

void configure_timer() {
    ledc_timer_config_t config{};
    config.speed_mode = kSpeedMode;
    config.duty_resolution = kResolution;
    config.timer_num = kTimer;
    config.freq_hz = kFrequencyHertz;
    config.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&config));
}

void configure_channel(gpio_num_t pin, ledc_channel_t channel) {
    ledc_channel_config_t config{};
    config.gpio_num = pin;
    config.speed_mode = kSpeedMode;
    config.channel = channel;
    config.timer_sel = kTimer;
    // Başlangıç duty'si sıfır: motor kıpırdamaz
    config.duty = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&config));
}

void apply_duty(ledc_channel_t channel, std::uint32_t duty) {
    ESP_ERROR_CHECK(ledc_set_duty(kSpeedMode, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(kSpeedMode, channel));
}

} // namespace

MotorDriver::MotorDriver(const MotorDriverPins& pins, const DutyLimits& limits)
    : pins_{pins}, duty_limiter_{limits} {
    configure_enable_pin(pins_.forward_enable);
    configure_enable_pin(pins_.reverse_enable);
    configure_timer();
    configure_channel(pins_.forward_drive, kForwardChannel);
    configure_channel(pins_.reverse_drive, kReverseChannel);
}

void MotorDriver::enable() {
    // Açılışta motor sıfır duty'den başlar
    duty_limiter_.reset();
    apply_duty_ratio(0.0F);
    ESP_ERROR_CHECK(gpio_set_level(pins_.forward_enable, 1));
    ESP_ERROR_CHECK(gpio_set_level(pins_.reverse_enable, 1));
    is_enabled_ = true;
}

void MotorDriver::disable() {
    // Önce sürücü kesilir, sonra duty sıfırlanır; rampa uygulanmaz
    ESP_ERROR_CHECK(gpio_set_level(pins_.forward_enable, 0));
    ESP_ERROR_CHECK(gpio_set_level(pins_.reverse_enable, 0));
    duty_limiter_.reset();
    apply_duty_ratio(0.0F);
    is_enabled_ = false;
}

bool MotorDriver::is_enabled() const {
    return is_enabled_;
}

void MotorDriver::set_target_duty_ratio(float target_duty_ratio) {
    duty_limiter_.set_target(target_duty_ratio);
}

void MotorDriver::update(float elapsed_seconds) {
    apply_duty_ratio(duty_limiter_.step(elapsed_seconds));
}

float MotorDriver::applied_duty_ratio() const {
    return duty_limiter_.current_duty_ratio();
}

void MotorDriver::apply_duty_ratio(float duty_ratio) {
    // Mutlak güvenlik: sınırlayıcıdan gelse bile değer -1..1 dışına çıkamaz
    const float safe_ratio = std::isnan(duty_ratio) ? 0.0F : std::clamp(duty_ratio, -1.0F, 1.0F);
    const auto duty = static_cast<std::uint32_t>(std::abs(safe_ratio) * static_cast<float>(kMaxDuty));
    const bool is_forward = safe_ratio >= 0.0F;

    // Önce kapanacak kanal sıfırlanır: iki kanal asla aynı anda açık kalmaz
    apply_duty(is_forward ? kReverseChannel : kForwardChannel, 0U);
    apply_duty(is_forward ? kForwardChannel : kReverseChannel, duty);
}

} // namespace pendulum::firmware

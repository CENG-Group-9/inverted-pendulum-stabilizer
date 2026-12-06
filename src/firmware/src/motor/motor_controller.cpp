#include "motor_controller.h"


#include <algorithm>
#include <cmath>
#include <cstdint>

#include "control_config.h"
#include "control_core.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

// ==== MotorDriver (BTS7960) ====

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

// ==== MotorController ====

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"motor"};
constexpr std::uint32_t kTaskStackBytes{4096};
// State Controller'dan bir üst öncelik: örnek yayınlanır yayınlanmaz motor güncellenir
constexpr UBaseType_t kTaskPriority{configMAX_PRIORITIES - 1};
// Kontrol döngüsüyle aynı çekirdek; Wi-Fi ve iletişim çekirdek 0'da kalır
constexpr BaseType_t kTaskCore{1};
constexpr float kMicrosecondsPerSecond{1000000.0F};

} // namespace

MotorController::MotorController(MotorDriver& motor_driver, QueueHandle_t state_mailbox)
    : motor_driver_{motor_driver}, state_mailbox_{state_mailbox}, gate_{config::kMotorSampleTimeoutSeconds} {}

MotorController::~MotorController() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void MotorController::start() {
    if (state_mailbox_ == nullptr) {
        ESP_LOGE(kLogTag, "No state mailbox; motor controller not started, motor stays off");
        return;
    }
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "motor", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "Motor task could not be created; motor stays off");
    }
}

float MotorController::applied_duty_ratio() const {
    return applied_duty_ratio_.load(std::memory_order_relaxed);
}

bool MotorController::is_motor_enabled() const {
    return is_motor_enabled_.load(std::memory_order_relaxed);
}

std::uint32_t MotorController::timeout_count() const {
    return timeout_count_.load(std::memory_order_relaxed);
}

void MotorController::task_entry(void* argument) {
    static_cast<MotorController*>(argument)->run();
}

void MotorController::run() {
    // Görev takılırsa watchdog sistemi yeniden başlatır; sürücü kapalı açılır
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    std::int64_t last_update_microseconds{esp_timer_get_time()};
    bool was_timed_out{true};
    for (;;) {
        StateSample sample{};
        // Zaman aşımı süresi kadar beklenir; o sürede örnek gelmezse motor kapatılır
        const bool has_sample{xQueueReceive(state_mailbox_, &sample, pdMS_TO_TICKS(config::kMotorSampleTimeoutMs)) ==
                              pdTRUE};

        const std::int64_t now_microseconds{esp_timer_get_time()};
        const float elapsed_seconds{static_cast<float>(now_microseconds - last_update_microseconds) /
                                    kMicrosecondsPerSecond};
        last_update_microseconds = now_microseconds;

        const MotorCommand command{has_sample
                                       ? gate_.on_sample(sample.outputs.motor_enabled, sample.outputs.target_duty_ratio)
                                       : gate_.on_elapsed(elapsed_seconds)};

        const bool is_timed_out{gate_.has_timed_out()};
        if (is_timed_out && !was_timed_out) {
            timeout_count_.fetch_add(1, std::memory_order_relaxed);
            ESP_LOGE(kLogTag, "State stream silent for %u ms; motor disabled",
                     static_cast<unsigned>(config::kMotorSampleTimeoutMs));
        }
        was_timed_out = is_timed_out;

        apply(command, elapsed_seconds);
        ESP_ERROR_CHECK(esp_task_wdt_reset());
    }
}

void MotorController::apply(const MotorCommand& command, float elapsed_seconds) {
    if (!command.is_enabled) {
        // Sürücü yalnızca açıksa kapatılır; her adımda EN pinine dokunulmaz
        if (motor_driver_.is_enabled()) {
            motor_driver_.disable();
        }
    } else {
        if (!motor_driver_.is_enabled()) {
            motor_driver_.enable();
        }
        motor_driver_.set_target_duty_ratio(command.target_duty_ratio);
        motor_driver_.update(elapsed_seconds);
    }
    applied_duty_ratio_.store(motor_driver_.applied_duty_ratio(), std::memory_order_relaxed);
    is_motor_enabled_.store(motor_driver_.is_enabled(), std::memory_order_relaxed);
}

} // namespace pendulum::firmware

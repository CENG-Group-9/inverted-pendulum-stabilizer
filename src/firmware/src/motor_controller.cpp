#include "motor_controller.h"

#include "control_config.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "state_sample.h"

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

#include "drivers/status_led.h"

#include <cstdint>

#include "esp_err.h"
#include "esp_log.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"status_led"};
constexpr std::uint32_t kBlinkPeriodMs{500};
constexpr std::uint32_t kBlinkTaskStackBytes{2048};
constexpr UBaseType_t kBlinkTaskPriority{1};
constexpr BaseType_t kBlinkTaskCore{0};

} // namespace

StatusLed::StatusLed(gpio_num_t pin) : pin_{pin} {
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << static_cast<std::uint32_t>(pin_);
    config.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_set_level(pin_, 0));
}

bool StatusLed::set_on(bool is_on) {
    return gpio_set_level(pin_, is_on ? 1U : 0U) == ESP_OK;
}

StatusLedBlinker::StatusLedBlinker(StatusLed& status_led) : status_led_{status_led} {}

StatusLedBlinker::~StatusLedBlinker() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void StatusLedBlinker::start() {
    const BaseType_t result{xTaskCreatePinnedToCore(task_entry, "status_led", kBlinkTaskStackBytes, this,
                                                    kBlinkTaskPriority, &task_handle_, kBlinkTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "Blink task could not be created");
    }
}

void StatusLedBlinker::task_entry(void* argument) {
    static_cast<StatusLedBlinker*>(argument)->run();
}

void StatusLedBlinker::run() {
    bool is_on{false};
    for (;;) {
        is_on = !is_on;
        if (!status_led_.set_on(is_on)) {
            ESP_LOGW(kLogTag, "LED level could not be set");
        }
        vTaskDelay(pdMS_TO_TICKS(kBlinkPeriodMs));
    }
}

} // namespace pendulum::firmware

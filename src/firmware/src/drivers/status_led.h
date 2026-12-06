#pragma once

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace pendulum::firmware {

// Kart üzerindeki tek renkli LED'i sürer
class StatusLed final {
public:
    explicit StatusLed(gpio_num_t pin);

    // Seviye ayarlanamazsa false döner
    [[nodiscard]] bool set_on(bool is_on);

private:
    gpio_num_t pin_;
};

// LED'i belirli aralıklarla yakıp söndürür; firmware'in çalıştığını gösterir
class StatusLedBlinker final {
public:
    explicit StatusLedBlinker(StatusLed& status_led);
    ~StatusLedBlinker();

    StatusLedBlinker(const StatusLedBlinker&) = delete;
    StatusLedBlinker& operator=(const StatusLedBlinker&) = delete;
    StatusLedBlinker(StatusLedBlinker&&) = delete;
    StatusLedBlinker& operator=(StatusLedBlinker&&) = delete;

    void start();

private:
    static void task_entry(void* argument);
    void run();

    StatusLed& status_led_;
    TaskHandle_t task_handle_{nullptr};
};

} // namespace pendulum::firmware

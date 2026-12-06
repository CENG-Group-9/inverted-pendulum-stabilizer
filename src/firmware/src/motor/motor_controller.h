#pragma once

#include <atomic>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor_command.h"
#include "motor_driver.h"

namespace pendulum::firmware {

// Motor Controller: state stream'deki motor komutunu (motor_enabled, target_duty_ratio) BTS7960'a uygular.
// Kendi görevinde çalışır; örnekler kesilirse motoru kendisi kapatır.
// Uyguladığı duty'yi State Controller'a geri bildirir (sıkışma kontrolü bunu kullanır).
class MotorController final {
public:
    // state_mailbox: StateStream::subscribe(1) ile açılmış posta kutusu
    MotorController(MotorDriver& motor_driver, QueueHandle_t state_mailbox);
    ~MotorController();

    MotorController(const MotorController&) = delete;
    MotorController& operator=(const MotorController&) = delete;
    MotorController(MotorController&&) = delete;
    MotorController& operator=(MotorController&&) = delete;

    void start();

    // Herhangi bir görevden okunabilir
    [[nodiscard]] float applied_duty_ratio() const;
    [[nodiscard]] bool is_motor_enabled() const;
    // Örnek gelmediği için motorun kaç kez kapatıldığı
    [[nodiscard]] std::uint32_t timeout_count() const;

private:
    static void task_entry(void* argument);
    void run();
    void apply(const MotorCommand& command, float elapsed_seconds);

    MotorDriver& motor_driver_;
    QueueHandle_t state_mailbox_;
    MotorCommandGate gate_;
    TaskHandle_t task_handle_{nullptr};

    std::atomic<float> applied_duty_ratio_{0.0F};
    std::atomic<bool> is_motor_enabled_{false};
    std::atomic<std::uint32_t> timeout_count_{0};
};

} // namespace pendulum::firmware

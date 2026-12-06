#pragma once

#include <atomic>
#include <cstdint>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor_control.h"

// ==== MotorDriver (BTS7960) ====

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

// ==== MotorController ====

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

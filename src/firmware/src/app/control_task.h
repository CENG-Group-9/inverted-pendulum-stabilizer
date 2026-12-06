#pragma once

#include "core/control_core.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "drivers/motor_driver.h"
#include "drivers/quadrature_encoder.h"

namespace pendulum::firmware {

// Bir encoder'ın teşhis bilgisi: ham sayım ve pinlerde görülen hareket
struct EncoderDiagnostics {
    std::int32_t raw_count;
    // bit0 = A, bit1 = B, bit2 = Z anlık seviyesi
    std::uint8_t pin_levels;
    // 200 Hz örneklemede A, B, Z pinlerinde görülen seviye değişimi sayısı
    std::uint32_t pin_toggle_counts[3];
    std::uint32_t index_event_count;
};

// Kontrol döngüsünün anlık görüntüsü; konsol gibi yavaş tüketiciler için
struct ControlSnapshot {
    ControlOutputs outputs;
    // Son Start komutunun sonucu; kabul edildiyse None
    StartRejection last_start_rejection;
    std::uint32_t overrun_count;
    EncoderDiagnostics cart_encoder;
    EncoderDiagnostics pendulum_encoder;
    // Sürücüye gerçekten uygulanan durum (rampa sonrası)
    float applied_duty_ratio;
    bool is_motor_enabled;
};

// Sabit periyotlu kontrol döngüsü: sensörleri okur, ControlCore'u çalıştırır, motoru sürer.
// USB ya da GUI bu döngünün parçası değildir; sadece komut kuyruğuna yazabilir.
class ControlTask final {
public:
    ControlTask(MotorDriver& motor_driver, const QuadratureEncoder& cart_encoder,
                const QuadratureEncoder& pendulum_encoder, ControlCore& control_core);
    ~ControlTask();

    ControlTask(const ControlTask&) = delete;
    ControlTask& operator=(const ControlTask&) = delete;
    ControlTask(ControlTask&&) = delete;
    ControlTask& operator=(ControlTask&&) = delete;

    void start();

    // Kuyruk doluysa komut atılır ve false döner
    [[nodiscard]] bool post_command(OperatorCommand command);

    [[nodiscard]] ControlSnapshot snapshot() const;

private:
    static void task_entry(void* argument);
    void run();
    void run_one_step();
    void apply_to_motor(const ControlOutputs& outputs, float elapsed_seconds);

    MotorDriver& motor_driver_;
    const QuadratureEncoder& cart_encoder_;
    const QuadratureEncoder& pendulum_encoder_;
    ControlCore& control_core_;

    QueueHandle_t command_queue_{nullptr};
    TaskHandle_t task_handle_{nullptr};
    mutable portMUX_TYPE snapshot_lock_ = portMUX_INITIALIZER_UNLOCKED;
    ControlSnapshot snapshot_{};

    std::int64_t last_step_microseconds_{0};
    std::int32_t last_cart_count_{0};
    std::int32_t last_pendulum_count_{0};
    EncoderDiagnostics make_diagnostics(const QuadratureEncoder& encoder, std::int32_t raw_count,
                                        std::uint8_t& previous_pin_levels, std::uint32_t (&toggle_counts)[3]) const;

    std::uint8_t previous_cart_pin_levels_{0};
    std::uint32_t cart_pin_toggle_counts_[3]{};
    std::uint8_t previous_pendulum_pin_levels_{0};
    std::uint32_t pendulum_pin_toggle_counts_[3]{};
};

} // namespace pendulum::firmware

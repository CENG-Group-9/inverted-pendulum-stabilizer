#pragma once

#include <cstdint>

#include "control_core.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor_controller.h"
#include "quadrature_encoder.h"
#include "state_sample.h"
#include "state_stream.h"

namespace pendulum::firmware {

// State Controller: sabit periyotta encoder'ları okur, ControlCore'u (ölçüm, güvenlik, mod, LQR/jog) çalıştırır
// ve sonucu state stream'e yayınlar. Motoru doğrudan sürmez; motor komutu da örneğin içindedir.
// Komutlar (PC, mobil, terminal) yalnızca komut kuyruğundan gelir.
class StateController final {
public:
    StateController(const QuadratureEncoder& cart_encoder, const QuadratureEncoder& pendulum_encoder,
                    ControlCore& control_core, const MotorController& motor_feedback, StateStream& state_stream);
    ~StateController();

    StateController(const StateController&) = delete;
    StateController& operator=(const StateController&) = delete;
    StateController(StateController&&) = delete;
    StateController& operator=(StateController&&) = delete;

    void start();

    // Herhangi bir görevden çağrılabilir; kuyruk doluysa komut atılır ve false döner
    [[nodiscard]] bool post_command(const CommandRequest& request);

private:
    static void task_entry(void* argument);
    void run();
    void run_one_step();
    EncoderDiagnostics make_diagnostics(const QuadratureEncoder& encoder, std::int32_t raw_count,
                                        std::uint8_t& previous_pin_levels, std::uint32_t (&toggle_counts)[3]) const;

    const QuadratureEncoder& cart_encoder_;
    const QuadratureEncoder& pendulum_encoder_;
    ControlCore& control_core_;
    const MotorController& motor_feedback_;
    StateStream& state_stream_;

    QueueHandle_t command_queue_{nullptr};
    TaskHandle_t task_handle_{nullptr};

    std::uint32_t sequence_{0};
    std::uint32_t overrun_count_{0};
    StartRejection last_start_rejection_{StartRejection::None};
    std::int64_t last_step_microseconds_{0};
    std::int32_t last_cart_count_{0};
    std::int32_t last_pendulum_count_{0};

    std::uint8_t previous_cart_pin_levels_{0};
    std::uint32_t cart_pin_toggle_counts_[3]{};
    std::uint8_t previous_pendulum_pin_levels_{0};
    std::uint32_t pendulum_pin_toggle_counts_[3]{};
};

} // namespace pendulum::firmware

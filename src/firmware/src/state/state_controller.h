#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "control_core.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor_controller.h"

// ==== QuadratureEncoder (PCNT) ====

namespace pendulum::firmware {

struct QuadratureEncoderPins {
    gpio_num_t channel_a;
    gpio_num_t channel_b;
    // Z (indeks) pini; encoder'da yoksa GPIO_NUM_NC verilir
    gpio_num_t index;
};

// A/B kanallarını PCNT donanımıyla 4 kenar sayımıyla okur; ham sayımı verir
class QuadratureEncoder final {
public:
    explicit QuadratureEncoder(const QuadratureEncoderPins& pins);
    ~QuadratureEncoder();

    QuadratureEncoder(const QuadratureEncoder&) = delete;
    QuadratureEncoder& operator=(const QuadratureEncoder&) = delete;
    QuadratureEncoder(QuadratureEncoder&&) = delete;
    QuadratureEncoder& operator=(QuadratureEncoder&&) = delete;

    // Okuma başarısız olursa değer döndürmez
    [[nodiscard]] std::optional<std::int32_t> count() const;

    // Teşhis için A, B ve Z pinlerinin anlık seviyesi (bit0=A, bit1=B, bit2=Z)
    [[nodiscard]] std::uint8_t pin_levels() const;

    // Z darbesi geldikçe artar; sıfır "hiç gelmedi" demektir
    [[nodiscard]] std::uint32_t index_event_count() const;
    // Son Z darbesi anındaki sayım
    [[nodiscard]] std::int32_t index_count() const;

private:
    static void index_interrupt_handler(void* argument);

    QuadratureEncoderPins pins_;
    gpio_num_t index_pin_;
    pcnt_unit_handle_t unit_{nullptr};
    pcnt_channel_handle_t channel_a_{nullptr};
    pcnt_channel_handle_t channel_b_{nullptr};
    std::atomic<std::uint32_t> index_event_count_{0};
    std::atomic<std::int32_t> index_count_{0};
};

} // namespace pendulum::firmware

// ==== StateStream ====

namespace pendulum::firmware {

// State Controller'dan abonelere giden "state stream".
// Her abonenin kendi kuyruğu vardır; yayın hiçbir zaman beklemez, yavaş abone kontrol döngüsünü yavaşlatamaz.
class StateStream final {
public:
    StateStream() = default;
    ~StateStream();

    StateStream(const StateStream&) = delete;
    StateStream& operator=(const StateStream&) = delete;
    StateStream(StateStream&&) = delete;
    StateStream& operator=(StateStream&&) = delete;

    // Görevler başlamadan önce çağrılmalıdır (abone listesi kilitsizdir).
    // length == 1: posta kutusu, her zaman en son örnek kalır (motor için).
    // length > 1: kuyruk dolarsa en eski örnek atılır (iletişim için).
    // Kuyruk açılamazsa nullptr döner.
    [[nodiscard]] QueueHandle_t subscribe(UBaseType_t length);

    void publish(const StateSample& sample);

private:
    static constexpr std::size_t kMaxSubscribers{4};

    std::array<QueueHandle_t, kMaxSubscribers> queues_{};
    std::array<bool, kMaxSubscribers> is_mailbox_{};
    std::size_t subscriber_count_{0};
};

} // namespace pendulum::firmware

// ==== StateController ====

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

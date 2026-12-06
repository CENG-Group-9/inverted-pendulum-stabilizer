#pragma once

#include <atomic>
#include <cstdint>
#include <optional>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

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

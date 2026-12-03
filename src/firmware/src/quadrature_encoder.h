#pragma once

#include <cstdint>
#include <optional>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

namespace pendulum::firmware {

struct QuadratureEncoderPins {
    gpio_num_t channel_a;
    gpio_num_t channel_b;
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

private:
    pcnt_unit_handle_t unit_{nullptr};
    pcnt_channel_handle_t channel_a_{nullptr};
    pcnt_channel_handle_t channel_b_{nullptr};
};

} // namespace pendulum::firmware

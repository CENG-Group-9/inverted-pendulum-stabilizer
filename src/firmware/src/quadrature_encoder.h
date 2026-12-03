#pragma once

#include <cstdint>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"

namespace pendulum::firmware {

// Counts a quadrature encoder with one PCNT unit on every edge of both channels (x4 decoding).
// The hardware counter is 16 bit; the driver accumulates overflows into a 32 bit count.
class QuadratureEncoder final {
public:
    QuadratureEncoder(gpio_num_t channel_a_pin, gpio_num_t channel_b_pin);

    QuadratureEncoder(const QuadratureEncoder&) = delete;
    QuadratureEncoder& operator=(const QuadratureEncoder&) = delete;

    // Edges since start, signed; zero at construction
    [[nodiscard]] std::int32_t count() const;

private:
    pcnt_unit_handle_t unit_{nullptr};
};

} // namespace pendulum::firmware

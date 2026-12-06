#pragma once

#include <array>

#include "core/i_controller.h"

namespace pendulum::firmware {

// u = -K * x; kazançlar "duty oranı / durum birimi" cinsinden verilir
class StateFeedbackController final : public IController {
public:
    using Gains = std::array<float, 4>;

    explicit StateFeedbackController(const Gains& gains);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;

private:
    Gains gains_;
};

} // namespace pendulum::firmware

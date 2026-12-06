#pragma once

#include "core/i_controller.h"

namespace pendulum::firmware {

struct SweepConfig {
    // Her iki yönde uygulanan duty oranının büyüklüğü
    float duty_ratio;
    // Araba bu konuma (başlangıca göre, çıkış mili radyanı) varınca yön değiştirir
    float turnaround_position_radians;
};

// Motor testi: önce artı yöne gider, ±dönüş konumunda yön değiştirir ve sağa sola gidip gelir
class SweepController final : public IController {
public:
    explicit SweepController(const SweepConfig& config);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;

private:
    SweepConfig config_;
    float direction_{1.0F};
};

} // namespace pendulum::firmware

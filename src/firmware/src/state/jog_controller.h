#pragma once

#include "i_controller.h"

namespace pendulum::firmware {

struct JogConfig {
    // Hız seviyeleri: en düşük başlangıç değeri ve en yüksek sınır
    float min_duty_ratio;
    float max_duty_ratio;
    // Yukarı/aşağı komutu başına duty değişimi
    float duty_step_ratio;
    // Konum sınırı (başlangıca göre, çıkış mili radyanı); motor burada durur
    float travel_limit_radians;
    // Sınıra bu kadar yaklaşınca hız doğrusal olarak sıfıra iner
    float taper_radians;
    // Son yön komutundan bu kadar süre sonra yeni komut gelmezse motor durur (tuş bırakıldı sayılır)
    float hold_timeout_seconds{0.6F};
    // false ise konum sınırı uygulanmaz; motor yalnızca tuş basılı tutuldukça gider
    bool is_travel_limited{true};
};

// Manuel sürüş: yön ve hız komutla seçilir, sınıra yaklaşırken hız düşer, sınırda motor durur
class JogController final : public IController {
public:
    explicit JogController(const JogConfig& config);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;
    void on_operator_command(OperatorCommand command) override;
    void advance_time(float elapsed_seconds) override;

    // Seçili hız seviyesi (0..1)
    [[nodiscard]] float duty_ratio() const;
    [[nodiscard]] float speed_setting_ratio() const override;

private:
    JogConfig config_;
    // +1 sağ, -1 sol, 0 duruyor
    float direction_{0.0F};
    float seconds_since_direction_command_{0.0F};
    float duty_ratio_;
};

} // namespace pendulum::firmware

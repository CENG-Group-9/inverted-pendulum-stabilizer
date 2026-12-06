#pragma once

#include <array>

#include "safety.h"

// ==== PlantState ====

namespace pendulum::firmware {

// Denetleyicinin gördüğü durum vektörü; birimler ve işaretler LQR kazancıyla birebir uyuşmalıdır
struct PlantState {
    // Araba konumu: çıkış milinin başlangıca göre dönüşü
    float cart_shaft_position_radians;
    float cart_shaft_speed_radians_per_second;
    // 0 = dik yukarı
    float pendulum_angle_radians;
    float pendulum_speed_radians_per_second;
};

} // namespace pendulum::firmware

// ==== IController ====

namespace pendulum::firmware {

// Her denetleyicinin (LQR, RL, ...) uyması gereken arayüz
class IController {
public:
    virtual ~IController() = default;

    // -1.0 tam geri, +1.0 tam ileri duty oranı döndürür
    [[nodiscard]] virtual float compute_duty_ratio(const PlantState& state) = 0;
    // Denetleyicinin iç durumunu sıfırlar; her başlatmada çağrılır
    virtual void reset() = 0;
    // Çalışırken gelen operatör komutları; komut kullanmayan denetleyiciler yok sayar
    virtual void on_operator_command(OperatorCommand /*command*/) {}
    // Her kontrol adımında çalışırken geçen süreyi bildirir; zamana bağlı denetleyiciler kullanır
    virtual void advance_time(float /*elapsed_seconds*/) {}
    // Operatörün seçtiği hız seviyesi (0..1); hız seçimi olmayan denetleyiciler 0 döndürür
    [[nodiscard]] virtual float speed_setting_ratio() const { return 0.0F; }

protected:
    IController() = default;
    IController(const IController&) = delete;
    IController& operator=(const IController&) = delete;
    IController(IController&&) = delete;
    IController& operator=(IController&&) = delete;
};

} // namespace pendulum::firmware

// ==== StateFeedbackController (LQR) ====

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

// ==== JogController ====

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

// ==== SweepController ====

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

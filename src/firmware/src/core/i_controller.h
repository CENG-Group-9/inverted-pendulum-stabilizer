#pragma once

#include "core/control_supervisor.h"
#include "core/plant_state.h"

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

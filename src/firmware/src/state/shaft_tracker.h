#pragma once

#include <cstdint>

namespace pendulum::firmware {

struct ShaftState {
    float position_radians;
    float speed_radians_per_second;
};

// Ham encoder sayımını çıkış mili açısına ve süzülmüş hıza çevirir; donanımdan bağımsızdır
class ShaftTracker final {
public:
    // direction_sign +1 veya -1 olmalıdır; başka değerler +1 sayılır
    ShaftTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign);

    // İlk çağrı konum sıfırını belirler; sonrakiler hız süzgecini günceller
    [[nodiscard]] ShaftState update(std::int32_t raw_count, float elapsed_seconds);

    // Sıfır noktasını unutur; bir sonraki update() yeni sıfırı belirler
    void rezero();

    [[nodiscard]] float radians_per_count() const;

private:
    float radians_per_count_;
    std::int32_t direction_sign_;
    bool is_initialized_{false};
    std::int32_t zero_count_{0};
    std::int32_t previous_count_{0};
    float filtered_speed_radians_per_second_{0.0F};
};

} // namespace pendulum::firmware

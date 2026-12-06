#pragma once

#include <cstdint>

// ==== ShaftTracker ====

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

// ==== PendulumAngleTracker ====

namespace pendulum::firmware {

// Encoder'ın Z (indeks) darbesinden gelen bilgi
struct IndexReading {
    // Z darbesi geldikçe artar; sıfır "henüz gelmedi" demektir
    std::uint32_t event_count;
    // Son Z darbesi anındaki ham sayım
    std::int32_t count_at_event;
};

struct PendulumState {
    // Z onaylanana (iki Z arası tam tur) kadar açı bilinmez; bu durumda angle_radians anlamsızdır
    bool is_angle_known;
    // 0 = dik yukarı, aralık [-pi, pi)
    float angle_radians;
    float speed_radians_per_second;
    // Ardışık iki Z arasında kaybolan ya da fazladan sayılan sayım (0 olmalı)
    std::int32_t index_error_counts;
};

// Göreli encoder sayımını Z darbesiyle mutlak sarkaç açısına çevirir; donanımdan bağımsızdır
class PendulumAngleTracker final {
public:
    PendulumAngleTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign,
                         float index_angle_radians);

    [[nodiscard]] PendulumState update(std::int32_t raw_count, const IndexReading& index,
                                       float elapsed_seconds);

private:
    void handle_index_event(std::int32_t count_at_event);

    std::int32_t counts_per_revolution_;
    std::int32_t direction_sign_;
    float index_angle_radians_;
    ShaftTracker speed_tracker_;
    // İlk Z "aday" olur; tam tur sonra doğru sayımla ikinci Z gelince açı bilinir
    bool has_reference_{false};
    bool is_angle_known_{false};
    std::uint32_t last_event_count_{0};
    std::int32_t reference_count_{0};
    std::int32_t index_error_counts_{0};
};

} // namespace pendulum::firmware

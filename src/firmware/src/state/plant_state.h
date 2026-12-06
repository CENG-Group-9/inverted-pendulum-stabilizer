#pragma once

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

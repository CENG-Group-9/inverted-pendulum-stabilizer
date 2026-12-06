#pragma once

namespace pendulum::firmware {

struct DutyLimits {
    // Duty oranının mutlak üst sınırı, 0.0 ile 1.0 arası
    float max_duty_ratio;
    // Duty'nin saniyede en fazla ne kadar değişebileceği
    float max_duty_change_per_second;
};

// Hedef duty'yi sınırlar ve eğimli (rampalı) değiştirir; donanımdan bağımsızdır
class DutyLimiter final {
public:
    explicit DutyLimiter(const DutyLimits& limits);

    // Geçersiz sayı sıfıra, aralık dışı değer sınıra çekilir
    void set_target(float target_duty_ratio);

    // Duty'yi hedefe doğru izin verilen adım kadar ilerletir ve yeni değeri döndürür
    [[nodiscard]] float step(float elapsed_seconds);

    // Rampa beklemeden hedef ve mevcut duty'yi sıfırlar
    void reset();

    [[nodiscard]] float current_duty_ratio() const;
    [[nodiscard]] float target_duty_ratio() const;

private:
    DutyLimits limits_;
    float target_duty_ratio_{0.0F};
    float current_duty_ratio_{0.0F};
};

} // namespace pendulum::firmware

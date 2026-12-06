#pragma once

#include <cstdint>

namespace pendulum::firmware {

enum class SafetyFault {
    None,
    InvalidMeasurement,
    PositionLimit,
    Overspeed,
    StallOrEncoderFailure,
    CommandTimeout,
    EncoderCountLoss,
};

struct SafetyLimits {
    // Başlangıç konumuna göre izin verilen mutlak konum
    float max_position_radians;
    float max_speed_radians_per_second;
    // Bu duty'nin üstünde mil dönmüyorsa motor sıkışmış ya da encoder bozuk sayılır
    float stall_duty_ratio_threshold;
    float stall_speed_radians_per_second;
    float stall_timeout_seconds;
    // Bu süre boyunca yeni komut gelmezse motor kesilir
    float command_timeout_seconds;
    // İki Z darbesi arasında kabul edilen en fazla sayım sapması
    std::int32_t max_index_error_counts{2};
};

struct SafetyInput {
    float position_radians;
    float speed_radians_per_second;
    float applied_duty_ratio;
    // Sarkaç encoder'ının Z kontrolünden gelen sapma; Z yoksa 0
    std::int32_t index_error_counts{0};
};

// Güvenlik kararlarını verir; ilk hata kilitlenir ve reset() ile temizlenir
class SafetyMonitor final {
public:
    explicit SafetyMonitor(const SafetyLimits& limits);

    // Yeni geçerli komut geldiğini bildirir
    void feed_command_watchdog();

    // Ölçümü değerlendirir ve (kilitli) hata durumunu döndürür
    [[nodiscard]] SafetyFault evaluate(const SafetyInput& input, float elapsed_seconds);

    [[nodiscard]] SafetyFault fault() const;
    [[nodiscard]] bool has_fault() const;
    void reset();

private:
    SafetyLimits limits_;
    SafetyFault fault_{SafetyFault::None};
    float seconds_since_command_{0.0F};
    float seconds_stalled_{0.0F};
};

[[nodiscard]] const char* to_string(SafetyFault fault);

} // namespace pendulum::firmware

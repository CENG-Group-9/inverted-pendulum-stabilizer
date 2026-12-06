#pragma once

#include <array>
#include <cstdint>
#include <limits>

#include "core/control_core.h"
#include "core/duty_limiter.h"
#include "config/hardware_constants.h"
#include "core/safety_monitor.h"
#include "controllers/state_feedback_controller.h"
#include "controllers/jog_controller.h"
#include "controllers/sweep_controller.h"

// Ayarlanabilir tüm değerler ve güvenlik sınırları sadece burada tanımlanır
namespace pendulum::firmware::config {

// ---- Çalışma profili ----
enum class OperatingProfile {
    // Sarkacı dik tutar (LQR); sarkaç encoder'ı ve kalibrasyon gerekir
    Balance,
    // Sadece motoru sağa sola gezdirir; araba encoder'ı yeterlidir
    MotorSweepTest,
    // Ok tuşlarıyla yön ve hız seçilir; araba encoder'ı yeterlidir
    ManualJog,
};
inline constexpr OperatingProfile kOperatingProfile{OperatingProfile::ManualJog};
inline constexpr bool kIsManualJog{kOperatingProfile == OperatingProfile::ManualJog};

// ---- Kontrol döngüsü ----
// FreeRTOS tick'i 1 kHz (sdkconfig.defaults); 5 ms = 200 Hz
inline constexpr std::uint32_t kControlPeriodMs{5};
inline constexpr float kControlPeriodSeconds{static_cast<float>(kControlPeriodMs) / 1000.0F};
// Bir adım beklenen sürenin bu katından uzun sürerse döngü yetişemiyor demektir
inline constexpr float kLoopOverrunFactor{3.0F};

// ---- Motor sürücü ----
// BTS7960 datasheet: PWM en fazla 25 kHz, besleme 5.5-27.5 V (mutlak sınır 45 V); biz 12 V ve 20 kHz kullanıyoruz.
inline constexpr DutyLimits kMotorLimits{
    kIsManualJog ? 1.00F : 0.50F, // manuel sürüşte %100'e izin verilir; diğer profillerde %50
    10.0F,                        // saniyede en fazla 10 duty değişimi; 0'dan %100'e 100 ms
};

// ---- Güvenlik sınırları ----
inline constexpr SafetyLimits kSafetyLimits{
    // Manuel sürüşte konum sınırı yoktur (operatörün isteğiyle); diğer profillerde ±10 rad, RAY BOYUNA GÖRE AYARLANMALI
    kIsManualJog ? std::numeric_limits<float>::infinity() : 10.0F,
    kIsManualJog ? 130.0F : 80.0F, // boşta hız %100'de ~105 rad/s, %50'de ~52 rad/s; üstü ölçüm hatasıdır
    0.25F, // bu duty'nin üstünde mil dönmeli
    0.5F,  // bunun altı "duruyor" sayılır
    1.0F,  // 1 saniye durursa sıkışma kabul edilir
    10.0F, // operatörden 10 saniye komut ya da heartbeat gelmezse motor kesilir
    2,     // iki Z arası en fazla 2 sayım sapma
};

inline constexpr SupervisorLimits kSupervisorLimits{
    0.20F, // başlatmak için sarkaç dik yukarıdan en fazla ~11 derece sapmış olabilir
    0.50F, // çalışırken ~29 dereceyi aşarsa sarkaç düştü kabul edilir
    // Z açısı ve yön işaretleri ölçülüp doğrulanmadan false kalır; denge profilinde motor hiç başlatılmaz
    false,
    // Motor testinde sarkaç aranmaz
    kOperatingProfile == OperatingProfile::Balance,
};

// ---- Motor testi (sağ-sol) ----
inline constexpr SweepConfig kSweepConfig{
    0.40F, // %40 duty
    3.0F,  // başlangıçtan ±3 rad (yaklaşık yarım tur) sonra yön değiştirir; atalet payı güvenlik sınırının altında kalmalı
};
static_assert(kSweepConfig.duty_ratio <= kMotorLimits.max_duty_ratio, "Sweep duty exceeds the motor driver duty limit");
static_assert(kSweepConfig.turnaround_position_radians * 2.0F <= kSafetyLimits.max_position_radians,
              "Sweep turnaround leaves too little margin before the safety position limit");

// ---- Manuel sürüş (ok tuşları) ----
inline constexpr JogConfig kJogConfig{
    0.20F, // başlangıç hızı %20
    1.00F, // en yüksek hız %100
    0.10F, // ↑/↓ başına %10
    8.0F,  // başlangıçtan ±8 rad'da motor durur; RAY BOYUNA GÖRE AYARLANMALI
    4.0F,  // sınıra son 4 rad'da hız doğrusal olarak düşer
    0.3F,  // tuş tekrarı akarken 0.3 sn komut gelmezse motor durur (macOS tekrar aralığı 180 ms)
    // Konum sınırı KAPALI: motor yalnızca tuş basılıyken gider. Sınır switch'i yoksa rayın ucunda tek koruma sıkışma kontrolüdür
    false,
    0.6F,  // ilk basıştan sonra 0.6 sn gider; macOS tekrar gecikmesi 450 ms (InitialKeyRepeat 30)
};
static_assert(kJogConfig.max_duty_ratio <= kMotorLimits.max_duty_ratio, "Jog max duty exceeds the motor driver duty limit");
static_assert(!kJogConfig.is_travel_limited || kJogConfig.travel_limit_radians < kSafetyLimits.max_position_radians,
              "Jog soft limit must stay below the hard safety position limit");

// ---- Denetleyici ----
// YER TUTUCU: LQR çıktısı gelene kadar sıfır; sıfır kazanç motoru sürmez
inline constexpr StateFeedbackController::Gains kStateFeedbackGains{0.0F, 0.0F, 0.0F, 0.0F};

inline constexpr ControlCoreConfig kControlCoreConfig{
    hardware::kCountsPerOutputRevolution,
    hardware::kCartEncoderDirectionSign,
    hardware::kPendulumCountsPerRevolution,
    hardware::kPendulumEncoderDirectionSign,
    hardware::kPendulumIndexAngleRadians,
    kSafetyLimits,
    kSupervisorLimits,
};

} // namespace pendulum::firmware::config

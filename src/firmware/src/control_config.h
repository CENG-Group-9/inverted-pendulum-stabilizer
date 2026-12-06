#pragma once

#include <array>
#include <cstdint>
#include <limits>

#include "control_core.h"
#include "duty_limiter.h"
#include "hardware_constants.h"
#include "safety_monitor.h"
#include "state_feedback_controller.h"
#include "jog_controller.h"
#include "sweep_controller.h"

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
inline constexpr bool kIsBalanceProfile{kOperatingProfile == OperatingProfile::Balance};

// ---- Kontrol döngüsü ----
// FreeRTOS tick'i 1 kHz (sdkconfig.defaults); 5 ms = 200 Hz
inline constexpr std::uint32_t kControlPeriodMs{5};
inline constexpr float kControlPeriodSeconds{static_cast<float>(kControlPeriodMs) / 1000.0F};
// Bir adım beklenen sürenin bu katından uzun sürerse döngü yetişemiyor demektir
inline constexpr float kLoopOverrunFactor{3.0F};

// ---- Motor Controller ----
// State stream bu kadar süre susarsa Motor Controller motoru kendisi kapatır (3 kontrol periyodu)
inline constexpr std::uint32_t kMotorSampleTimeoutMs{3 * kControlPeriodMs};
inline constexpr float kMotorSampleTimeoutSeconds{static_cast<float>(kMotorSampleTimeoutMs) / 1000.0F};

// ---- Communication Controller ----
// Telemetri 20 ms (50 Hz); kontrol döngüsünün her 4. örneği gönderilir
inline constexpr std::uint32_t kTelemetryPeriodMs{20};
// "mode," satırı değişmese de bu aralıkla tekrarlanır; mobil uygulama 1 sn sonra eski modu unutur
inline constexpr std::uint32_t kModeRepeatPeriodMs{500};

// USB seri (UART0) iki şekilde kullanılabilir; ikisi aynı anda olamaz çünkü ikisi de aynı girişi okur
enum class PcLinkMode {
    // PC GUI protokolü: CSV telemetri, mode/fault/ack satırları, metin komutları
    TelemetryProtocol,
    // Eski renkli terminal: ok tuşlarıyla manuel sürüş, ayrıntılı encoder teşhisi
    BenchConsole,
};
inline constexpr PcLinkMode kPcLinkMode{PcLinkMode::TelemetryProtocol};

// Mobil uygulama ESP32-S3'ün açtığı Wi-Fi ağına bağlanır: ws://192.168.4.1:80/ws
inline constexpr bool kIsMobileLinkEnabled{true};
inline constexpr const char* kWifiAccessPointSsid{"pendulum-g9"};
// WPA2: en az 8 karakter
inline constexpr const char* kWifiAccessPointPassword{"pendulum396"};
inline constexpr std::uint8_t kWifiAccessPointChannel{6};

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
    0.6F,  // yön tuşu 0.6 sn yenilenmezse motor durur (tuş basılı tutuldukça tekrar olayları gelir)
    // Konum sınırı KAPALI: motor yalnızca tuş basılıyken gider. Sınır switch'i yoksa rayın ucunda tek koruma sıkışma kontrolüdür
    false,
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

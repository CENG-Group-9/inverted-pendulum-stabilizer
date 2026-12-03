#include <cstdint>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hardware_constants.h"
#include "motor_driver.h"
#include "pin_config.h"
#include "quadrature_encoder.h"
#include "safety_monitor.h"
#include "shaft_tracker.h"

namespace {

// Monitörde satırın başında görünen etiket
constexpr const char* kLogTag{"main"};

// Bench testi: düşük duty ve kısa adımlar, araba raydan fırlamasın diye
constexpr float kBenchMaxDutyRatio{0.20F};
constexpr float kBenchDutyStepRatio{0.05F};
constexpr std::uint32_t kBenchStepHoldMs{600};
constexpr std::uint32_t kBenchPauseMs{1500};
constexpr std::uint32_t kBenchStartDelayMs{3000};
constexpr std::uint32_t kBenchUpdatePeriodMs{10};
constexpr std::uint32_t kBenchTicksPerLog{50};
constexpr float kMicrosecondsPerSecond{1000000.0F};

// Sürücü seviyesinde mutlak sınırlar: tepe duty ve duty'nin değişim hızı
constexpr pendulum::firmware::DutyLimits kMotorLimits{
    0.30F, // en fazla %30 duty
    0.40F, // saniyede en fazla 0.40 duty değişimi
};

// Bench sınırları: motor boşta, ray yok; gerçek ray için konum sınırı yeniden hesaplanmalı
constexpr pendulum::firmware::SafetyLimits kSafetyLimits{
    70.0F, // en fazla ~11 mil turu (testte en fazla ~50 rad beklenir)
    60.0F, // %30 duty'de boşta hız ~31 rad/s; üstü ölçüm hatasıdır
    0.15F, // bu duty'nin üstünde mil dönmeli
    0.5F,  // bunun altı "duruyor" sayılır
    1.0F,  // 1 saniye durursa sıkışma kabul edilir
    0.5F,  // 0.5 saniye komut gelmezse kes
};

// Bench testinin ihtiyaç duyduğu nesneleri bir arada tutar
struct BenchRig {
    pendulum::firmware::MotorDriver& motor_driver;
    const pendulum::firmware::QuadratureEncoder& encoder;
    pendulum::firmware::ShaftTracker& shaft_tracker;
    pendulum::firmware::SafetyMonitor& safety_monitor;
    std::int64_t last_tick_microseconds;
    std::uint32_t ticks_since_log;
};

void wait_ms(std::uint32_t duration_ms) {
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
}

// Hata durumunda motoru anında keser
void trip_to_safe_state(BenchRig& rig, const char* reason) {
    rig.motor_driver.disable();
    ESP_LOGE(kLogTag, "SAFETY TRIP: %s. Motor disabled", reason);
}

// Tek kontrol adımı: ölç, güvenliği denetle, sonra motoru güncelle; false dönerse motor kesilmiştir
[[nodiscard]] bool run_control_tick(BenchRig& rig) {
    const std::int64_t now_microseconds{esp_timer_get_time()};
    const float elapsed_seconds{static_cast<float>(now_microseconds - rig.last_tick_microseconds) /
                                kMicrosecondsPerSecond};
    rig.last_tick_microseconds = now_microseconds;

    const auto raw_count{rig.encoder.count()};
    if (!raw_count.has_value()) {
        trip_to_safe_state(rig, "encoder read failed");
        return false;
    }

    const auto shaft_state{rig.shaft_tracker.update(*raw_count, elapsed_seconds)};

    // Bench testinde komutu bu kod verir; bu yüzden zaman aşımı sayacı her adımda beslenir
    rig.safety_monitor.feed_command_watchdog();
    const auto fault{rig.safety_monitor.evaluate(
        pendulum::firmware::SafetyInput{shaft_state.position_radians, shaft_state.speed_radians_per_second,
                                        rig.motor_driver.applied_duty_ratio()},
        elapsed_seconds)};
    if (fault != pendulum::firmware::SafetyFault::None) {
        trip_to_safe_state(rig, pendulum::firmware::to_string(fault));
        return false;
    }

    rig.motor_driver.update(elapsed_seconds);

    if (++rig.ticks_since_log >= kBenchTicksPerLog) {
        rig.ticks_since_log = 0;
        ESP_LOGI(kLogTag, "count=%ld position=%.2f rad speed=%.2f rad/s duty=%.2f", static_cast<long>(*raw_count),
                 static_cast<double>(shaft_state.position_radians),
                 static_cast<double>(shaft_state.speed_radians_per_second),
                 static_cast<double>(rig.motor_driver.applied_duty_ratio()));
    }
    return true;
}

// Hedefi sabit tutarken kontrol adımlarını çalıştırır; rampa burada işler
[[nodiscard]] bool hold_target_ms(BenchRig& rig, std::uint32_t duration_ms) {
    for (std::uint32_t elapsed_ms{0}; elapsed_ms < duration_ms; elapsed_ms += kBenchUpdatePeriodMs) {
        if (!run_control_tick(rig)) {
            return false;
        }
        wait_ms(kBenchUpdatePeriodMs);
    }
    return true;
}

[[nodiscard]] bool run_duty_step(BenchRig& rig, float duty_ratio) {
    ESP_LOGI(kLogTag, "target duty_ratio=%.2f", static_cast<double>(duty_ratio));
    rig.motor_driver.set_target_duty_ratio(duty_ratio);
    return hold_target_ms(rig, kBenchStepHoldMs);
}

// Duty'yi sıfırdan hedef işarete doğru kademeli artırır, sonra kademeli azaltır
[[nodiscard]] bool run_duty_ramp(BenchRig& rig, float direction_sign) {
    const int step_count{static_cast<int>(kBenchMaxDutyRatio / kBenchDutyStepRatio)};

    for (int step_index{1}; step_index <= step_count; ++step_index) {
        if (!run_duty_step(rig, direction_sign * kBenchDutyStepRatio * static_cast<float>(step_index))) {
            return false;
        }
    }
    for (int step_index{step_count - 1}; step_index >= 0; --step_index) {
        if (!run_duty_step(rig, direction_sign * kBenchDutyStepRatio * static_cast<float>(step_index))) {
            return false;
        }
    }
    return true;
}

void run_motor_bench_test(BenchRig& rig) {
    ESP_LOGW(kLogTag, "Motor test starts in %u ms", static_cast<unsigned>(kBenchStartDelayMs));
    wait_ms(kBenchStartDelayMs);

    rig.last_tick_microseconds = esp_timer_get_time();
    rig.motor_driver.enable();

    ESP_LOGI(kLogTag, "Forward ramp");
    if (!run_duty_ramp(rig, 1.0F) || !hold_target_ms(rig, kBenchPauseMs)) {
        return;
    }

    ESP_LOGI(kLogTag, "Reverse ramp");
    if (!run_duty_ramp(rig, -1.0F)) {
        return;
    }

    rig.motor_driver.disable();
    ESP_LOGI(kLogTag, "Motor test finished, driver disabled");
}

} // namespace

extern "C" void app_main() { // ESP-IDF, firmware başladığında bu giriş fonksiyonunu çağırır.
    
    // extern "C", fonksiyon adının C++ isim dönüştürmesine uğramamasını sağlar.
    ESP_LOGI(kLogTag, "Firmware started"); // Başlangıç mesajını bilgi seviyesinde loglar.

    // Motor sürücüsünün ileri/geri PWM ve enable pinlerini bir arada tutan yapı oluşturulur.
    const pendulum::firmware::MotorDriverPins motor_driver_pins{
        pendulum::firmware::pins::kMotorDriverForwardDrivePin,
        pendulum::firmware::pins::kMotorDriverReverseDrivePin,
        pendulum::firmware::pins::kMotorDriverForwardEnablePin,
        pendulum::firmware::pins::kMotorDriverReverseEnablePin,
    };

    // MotorDriver nesnesi oluşturulur; kurucusu pinleri, PWM zamanlayıcısını
    // ve kanallarını yapılandırır. Sürücü başlangıçta kapalı ve duty sıfırdır.
    pendulum::firmware::MotorDriver motor_driver{motor_driver_pins, kMotorLimits};

    // Araba encoder'ı PCNT donanımıyla okunur; sayım çıkış mili açısına çevrilir.
    const pendulum::firmware::QuadratureEncoder cart_encoder{pendulum::firmware::QuadratureEncoderPins{
        pendulum::firmware::pins::kCartEncoderChannelAPin,
        pendulum::firmware::pins::kCartEncoderChannelBPin,
    }};
    pendulum::firmware::ShaftTracker shaft_tracker{pendulum::firmware::hardware::kCountsPerOutputRevolution,
                                                   pendulum::firmware::hardware::kCartEncoderDirectionSign};
    pendulum::firmware::SafetyMonitor safety_monitor{kSafetyLimits};

    // Motoru enable eder; güvenlik denetimi altında duty'yi ileri ve geri yönde kademeli değiştirir
    // ve test sonunda sürücüyü kapatır. Herhangi bir güvenlik hatasında motor anında kesilir.
    BenchRig bench_rig{motor_driver, cart_encoder, shaft_tracker, safety_monitor, 0, 0};
    run_motor_bench_test(bench_rig);
}

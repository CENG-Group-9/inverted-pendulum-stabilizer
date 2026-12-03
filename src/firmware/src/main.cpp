#include <cstdint>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_driver.h"
#include "pin_config.h"

namespace {

// Monitörde satırın başında görünen etiket
constexpr const char* kLogTag{"main"};

// Bench testi: düşük duty ve kısa adımlar, araba raydan fırlamasın diye
constexpr float kBenchMaxDutyRatio{0.20F};
constexpr float kBenchDutyStepRatio{0.05F};
constexpr std::uint32_t kBenchStepHoldMs{600};
constexpr std::uint32_t kBenchPauseMs{1500};
constexpr std::uint32_t kBenchStartDelayMs{3000};

void wait_ms(std::uint32_t duration_ms) {
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
}

// Duty'yi sıfırdan hedef işarete doğru kademeli artırır, sonra kademeli azaltır
void run_duty_ramp(pendulum::firmware::MotorDriver& motor_driver, float direction_sign) {
    const int step_count{static_cast<int>(kBenchMaxDutyRatio / kBenchDutyStepRatio)};

    for (int step_index{1}; step_index <= step_count; ++step_index) {
        const float duty_ratio{direction_sign * kBenchDutyStepRatio * static_cast<float>(step_index)};
        ESP_LOGI(kLogTag, "duty_ratio=%.2f", static_cast<double>(duty_ratio));
        motor_driver.set_duty_ratio(duty_ratio);
        wait_ms(kBenchStepHoldMs);
    }
    for (int step_index{step_count - 1}; step_index >= 0; --step_index) {
        const float duty_ratio{direction_sign * kBenchDutyStepRatio * static_cast<float>(step_index)};
        ESP_LOGI(kLogTag, "duty_ratio=%.2f", static_cast<double>(duty_ratio));
        motor_driver.set_duty_ratio(duty_ratio);
        wait_ms(kBenchStepHoldMs);
    }
}

void run_motor_bench_test(pendulum::firmware::MotorDriver& motor_driver) {
    ESP_LOGW(kLogTag, "Motor test starts in %u ms", static_cast<unsigned>(kBenchStartDelayMs));
    wait_ms(kBenchStartDelayMs);

    motor_driver.enable();

    ESP_LOGI(kLogTag, "Forward ramp");
    run_duty_ramp(motor_driver, 1.0F);
    wait_ms(kBenchPauseMs);

    ESP_LOGI(kLogTag, "Reverse ramp");
    run_duty_ramp(motor_driver, -1.0F);

    motor_driver.disable();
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
    pendulum::firmware::MotorDriver motor_driver{motor_driver_pins};

    // Motoru enable eder; önce bekler, ardından duty oranını ileri ve geri
    // yönde kademeli değiştirip test sonunda sürücüyü kapatır.
    run_motor_bench_test(motor_driver);
}

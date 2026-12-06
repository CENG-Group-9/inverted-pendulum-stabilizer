#include "config/control_config.h"
#include "app/control_task.h"
#include "esp_log.h"
#include "controllers/jog_controller.h"
#include "drivers/motor_driver.h"
#include "app/operator_console.h"
#include "config/pin_config.h"
#include "drivers/quadrature_encoder.h"
#include "drivers/status_led.h"
#include "controllers/state_feedback_controller.h"
#include "controllers/sweep_controller.h"

namespace {

// Monitörde satırın başında görünen etiket
constexpr const char* kLogTag{"main"};

} // namespace

extern "C" void app_main() { // ESP-IDF, firmware başladığında bu giriş fonksiyonunu çağırır.
    ESP_LOGI(kLogTag, "Firmware started; motor stays disarmed until the operator sends start");

    // Görevler app_main döndükten sonra da çalışır; nesneler bu yüzden static'tir.
    // Sürücü başlangıçta kapalı ve duty sıfırdır.
    static pendulum::firmware::MotorDriver motor_driver{
        pendulum::firmware::MotorDriverPins{
            pendulum::firmware::pins::kMotorDriverForwardDrivePin,
            pendulum::firmware::pins::kMotorDriverReverseDrivePin,
            pendulum::firmware::pins::kMotorDriverForwardEnablePin,
            pendulum::firmware::pins::kMotorDriverReverseEnablePin,
        },
        pendulum::firmware::config::kMotorLimits};

    // Araba encoder'ı (Z yok) ve sarkaç encoder'ı (Z ile mutlak açı) PCNT donanımıyla okunur.
    static const pendulum::firmware::QuadratureEncoder cart_encoder{pendulum::firmware::QuadratureEncoderPins{
        pendulum::firmware::pins::kCartEncoderChannelAPin,
        pendulum::firmware::pins::kCartEncoderChannelBPin,
        GPIO_NUM_NC,
    }};
    static const pendulum::firmware::QuadratureEncoder pendulum_encoder{pendulum::firmware::QuadratureEncoderPins{
        pendulum::firmware::pins::kPendulumEncoderChannelAPin,
        pendulum::firmware::pins::kPendulumEncoderChannelBPin,
        pendulum::firmware::pins::kPendulumEncoderIndexPin,
    }};

    static pendulum::firmware::StateFeedbackController balance_controller{
        pendulum::firmware::config::kStateFeedbackGains};
    static pendulum::firmware::SweepController sweep_controller{pendulum::firmware::config::kSweepConfig};
    static pendulum::firmware::JogController jog_controller{pendulum::firmware::config::kJogConfig};
    // Çalışma profiline göre denetleyici seçilir
    static pendulum::firmware::IController& controller{
        pendulum::firmware::config::kOperatingProfile == pendulum::firmware::config::OperatingProfile::Balance
            ? static_cast<pendulum::firmware::IController&>(balance_controller)
            : pendulum::firmware::config::kOperatingProfile == pendulum::firmware::config::OperatingProfile::MotorSweepTest
                  ? static_cast<pendulum::firmware::IController&>(sweep_controller)
                  : static_cast<pendulum::firmware::IController&>(jog_controller)};
    static pendulum::firmware::ControlCore control_core{pendulum::firmware::config::kControlCoreConfig, controller};
    static pendulum::firmware::ControlTask control_task{motor_driver, cart_encoder, pendulum_encoder, control_core};
    static pendulum::firmware::OperatorConsole operator_console{control_task};

    // Yanıp sönen LED firmware'in çalıştığını gösterir; kontrol döngüsünden bağımsızdır.
    static pendulum::firmware::StatusLed status_led{pendulum::firmware::pins::kStatusLedPin};
    static pendulum::firmware::StatusLedBlinker status_led_blinker{status_led};

    status_led_blinker.start();
    control_task.start();
    operator_console.start();
}

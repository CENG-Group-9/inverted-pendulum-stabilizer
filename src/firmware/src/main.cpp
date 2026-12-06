#include "control_config.h"
#include "communication_controller.h"
#include "esp_log.h"
#include "jog_controller.h"
#include "mobile_websocket_link.h"
#include "motor_controller.h"
#include "motor_driver.h"
#include "operator_console.h"
#include "pc_serial_link.h"
#include "pin_config.h"
#include "quadrature_encoder.h"
#include "state_controller.h"
#include "state_feedback_controller.h"
#include "state_stream.h"
#include "status_led.h"
#include "sweep_controller.h"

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

    // ---- Üç ana parça: State Controller → state stream → Motor Controller ve Communication Controller ----
    // Abonelikler görevler başlamadan açılır
    static pendulum::firmware::StateStream state_stream;
    // Motor her zaman en son komutu görür (posta kutusu); iletişim ack kaçırmasın diye kuyruk alır
    const QueueHandle_t motor_mailbox{state_stream.subscribe(1)};
    const QueueHandle_t communication_queue{state_stream.subscribe(16)};
    const QueueHandle_t console_mailbox{
        pendulum::firmware::config::kPcLinkMode == pendulum::firmware::config::PcLinkMode::BenchConsole
            ? state_stream.subscribe(1)
            : nullptr};

    static pendulum::firmware::MotorController motor_controller{motor_driver, motor_mailbox};
    static pendulum::firmware::StateController state_controller{cart_encoder, pendulum_encoder, control_core,
                                                                motor_controller, state_stream};
    static pendulum::firmware::CommunicationController communication_controller{state_controller,
                                                                                communication_queue};

    // PC: USB seri (UART0). Bench konsolu seçiliyse protokol yerine eski renkli terminal çalışır
    static pendulum::firmware::PcSerialLink pc_link{communication_controller};
    static pendulum::firmware::OperatorConsole operator_console{state_controller, console_mailbox};
    if (pendulum::firmware::config::kPcLinkMode == pendulum::firmware::config::PcLinkMode::TelemetryProtocol) {
        communication_controller.attach_link(pendulum::firmware::CommandSource::Pc, &pc_link);
    }

    // Mobil: Wi-Fi erişim noktası + WebSocket. Açılamazsa kontrol ve PC bağlantısı yine çalışır
    static pendulum::firmware::MobileWebSocketLink mobile_link{
        communication_controller,
        pendulum::firmware::MobileLinkConfig{pendulum::firmware::config::kWifiAccessPointSsid,
                                             pendulum::firmware::config::kWifiAccessPointPassword,
                                             pendulum::firmware::config::kWifiAccessPointChannel}};
    if (pendulum::firmware::config::kIsMobileLinkEnabled && mobile_link.start()) {
        communication_controller.attach_link(pendulum::firmware::CommandSource::Mobile, &mobile_link);
    }

    // Yanıp sönen LED firmware'in çalıştığını gösterir; kontrol döngüsünden bağımsızdır.
    static pendulum::firmware::StatusLed status_led{pendulum::firmware::pins::kStatusLedPin};
    static pendulum::firmware::StatusLedBlinker status_led_blinker{status_led};

    status_led_blinker.start();
    // Önce motor (komut bekler, gelmezse motor kapalı kalır), sonra durum döngüsü, en son iletişim
    motor_controller.start();
    state_controller.start();
    communication_controller.start();
    if (pendulum::firmware::config::kPcLinkMode == pendulum::firmware::config::PcLinkMode::TelemetryProtocol) {
        pc_link.start();
    } else {
        operator_console.start();
    }
}

#include <cstdint>

#include "communication_controller.h"
#include "control_config.h"
#include "controllers.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_controller.h"
#include "operator_console.h"
#include "pin_config.h"
#include "state_controller.h"

// ==== Durum LED'i (firmware çalışıyor göstergesi) ====

namespace pendulum::firmware {

// Kart üzerindeki tek renkli LED'i sürer
class StatusLed final {
public:
    explicit StatusLed(gpio_num_t pin);

    // Seviye ayarlanamazsa false döner
    [[nodiscard]] bool set_on(bool is_on);

private:
    gpio_num_t pin_;
};

// LED'i belirli aralıklarla yakıp söndürür; firmware'in çalıştığını gösterir
class StatusLedBlinker final {
public:
    explicit StatusLedBlinker(StatusLed& status_led);
    ~StatusLedBlinker();

    StatusLedBlinker(const StatusLedBlinker&) = delete;
    StatusLedBlinker& operator=(const StatusLedBlinker&) = delete;
    StatusLedBlinker(StatusLedBlinker&&) = delete;
    StatusLedBlinker& operator=(StatusLedBlinker&&) = delete;

    void start();

private:
    static void task_entry(void* argument);
    void run();

    StatusLed& status_led_;
    TaskHandle_t task_handle_{nullptr};
};

} // namespace pendulum::firmware

namespace pendulum::firmware {

namespace {

constexpr const char* kStatusLedLogTag{"status_led"};
constexpr std::uint32_t kBlinkPeriodMs{500};
constexpr std::uint32_t kBlinkTaskStackBytes{2048};
constexpr UBaseType_t kBlinkTaskPriority{1};
constexpr BaseType_t kBlinkTaskCore{0};

} // namespace

StatusLed::StatusLed(gpio_num_t pin) : pin_{pin} {
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << static_cast<std::uint32_t>(pin_);
    config.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_set_level(pin_, 0));
}

bool StatusLed::set_on(bool is_on) {
    return gpio_set_level(pin_, is_on ? 1U : 0U) == ESP_OK;
}

StatusLedBlinker::StatusLedBlinker(StatusLed& status_led) : status_led_{status_led} {}

StatusLedBlinker::~StatusLedBlinker() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void StatusLedBlinker::start() {
    const BaseType_t result{xTaskCreatePinnedToCore(task_entry, "status_led", kBlinkTaskStackBytes, this,
                                                    kBlinkTaskPriority, &task_handle_, kBlinkTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kStatusLedLogTag, "Blink task could not be created");
    }
}

void StatusLedBlinker::task_entry(void* argument) {
    static_cast<StatusLedBlinker*>(argument)->run();
}

void StatusLedBlinker::run() {
    bool is_on{false};
    for (;;) {
        is_on = !is_on;
        if (!status_led_.set_on(is_on)) {
            ESP_LOGW(kStatusLedLogTag, "LED level could not be set");
        }
        vTaskDelay(pdMS_TO_TICKS(kBlinkPeriodMs));
    }
}

} // namespace pendulum::firmware

// ==== Giriş noktası ====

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

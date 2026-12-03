#include <cstdint>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_driver.h"
#include "pin_config.h"
#include "quadrature_encoder.h"
#include "rig_supervisor.h"
#include "simulated_rig.h"
#include "websocket_server.h"
#include "wifi_access_point.h"

extern "C" {
#include "pendulum_state_estimator.h"
#include "rig_constants.h"
}

namespace {

using pendulum::firmware::LimitSwitchState;
using pendulum::firmware::MotorCommand;
using pendulum::firmware::MotorDriver;
using pendulum::firmware::QuadratureEncoder;
using pendulum::firmware::RigSupervisor;
using pendulum::firmware::WebSocketServer;

// Monitörde satırın başında görünen etiket
constexpr const char* kLogTag{"main"};

// true: only the motor bench test below runs, no Wi-Fi and no control loop
constexpr bool kRunMotorBenchTest{false};
// swing_up and hold_upright stay rejected until the controller is tried on the rig
// Build environment esp32dev-sim: a cart-pole model replaces the encoders and the motor stays
// off, so the link and the app can be tried without the rig
#ifdef PENDULUM_SIMULATED_RIG
constexpr bool kIsRigSimulated{true};
#else
constexpr bool kIsRigSimulated{false};
#endif
// Swing-up and stabilize run only on the model until the controller is tried on the rig
constexpr bool kAreBalanceModesEnabled{kIsRigSimulated};

// Network the phone joins; the app connects to ws://192.168.4.1:80/ws
constexpr const char* kAccessPointSsid{"Pendulum-ESP32"};
constexpr const char* kAccessPointPassword{"pendulum9"};
constexpr std::uint8_t kAccessPointChannel{6};
constexpr std::uint8_t kAccessPointMaxConnections{4};
// The default (about 20 dBm) dropped the USB link of the DevKit on a laptop port
constexpr float kAccessPointMaxTransmitPowerDbm{8.5F};
constexpr std::uint16_t kWebSocketPort{80};
constexpr const char* kWebSocketPath{"/ws"};

// Directions, checked on the rig: +x is toward the right limit switch, the rod angle grows
// when it tips toward +x, and a positive duty pushes the cart toward +x. Flip a sign here if
// the rig disagrees.
constexpr int kCartEncoderSign{1};
constexpr int kPendulumEncoderSign{1};
constexpr float kMotorDirectionSign{1.0F};

// At power-on the cart stands at the rail centre and the rod hangs still (angle pi)
constexpr std::int32_t kPendulumCountsPerHalfTurn{1200};

// The limit switches pull their pin to ground when pressed; two equal samples in a row count
constexpr int kLimitSwitchPressedLevel{0};

// FreeRTOS ticks at 1 kHz (sdkconfig.defaults), so the period is a whole number of ticks
constexpr std::uint32_t kControlPeriodMs{
    static_cast<std::uint32_t>(RIG_CONTROL_PERIOD_SECONDS * 1000.0F + 0.5F)};
constexpr UBaseType_t kControlTaskPriority{configMAX_PRIORITIES - 2};
constexpr std::uint32_t kControlTaskStackBytes{8192};
constexpr BaseType_t kControlTaskCore{1};
// A status line on the serial console shows who is connected without a debugger
constexpr std::uint32_t kStatusLogPeriodMs{2000};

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
void run_duty_ramp(MotorDriver& motor_driver, float direction_sign) {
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

void run_motor_bench_test(MotorDriver& motor_driver) {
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

// Pressed only after two equal samples in a row, so a single glitch never raises a fault
class DebouncedSwitch final {
public:
    explicit DebouncedSwitch(gpio_num_t pin) : pin_{pin} {
        gpio_config_t config{};
        config.pin_bit_mask = 1ULL << static_cast<std::uint32_t>(pin);
        config.mode = GPIO_MODE_INPUT;
        // Not fitted yet: the pull-up keeps an open pin at "not pressed"
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&config));
    }

    bool update() {
        const bool sample = gpio_get_level(pin_) == kLimitSwitchPressedLevel;
        if (sample == last_sample_) {
            is_pressed_ = sample;
        }
        last_sample_ = sample;
        return is_pressed_;
    }

private:
    gpio_num_t pin_;
    bool last_sample_{false};
    bool is_pressed_{false};
};

// Everything the control task and the server callbacks share
struct Rig {
    explicit Rig(const pendulum::firmware::MotorDriverPins& motor_driver_pins)
        : motor_driver{motor_driver_pins},
          cart_encoder{pendulum::firmware::pins::kCartEncoderChannelAPin,
                       pendulum::firmware::pins::kCartEncoderChannelBPin},
          pendulum_encoder{pendulum::firmware::pins::kPendulumEncoderChannelAPin,
                           pendulum::firmware::pins::kPendulumEncoderChannelBPin},
          left_switch{pendulum::firmware::pins::kLimitSwitchLeftPin},
          right_switch{pendulum::firmware::pins::kLimitSwitchRightPin} {}

    MotorDriver motor_driver;
    QuadratureEncoder cart_encoder;
    QuadratureEncoder pendulum_encoder;
    DebouncedSwitch left_switch;
    DebouncedSwitch right_switch;
    PendulumStateEstimator estimator{};
    pendulum::firmware::SimulatedRig simulated_rig;
    // Last measured state, for the status line (guarded by supervisor_mutex)
    PendulumState last_state{};
    std::mutex supervisor_mutex;
    RigSupervisor supervisor{kAreBalanceModesEnabled};
    WebSocketServer* server{nullptr};
    TaskHandle_t control_task{nullptr};
};

void apply_motor_command(MotorDriver& motor_driver, const MotorCommand& command,
                         bool& is_driver_enabled) {
    if (!command.is_driver_enabled) {
        if (is_driver_enabled) {
            motor_driver.disable();
            is_driver_enabled = false;
        }
        return;
    }
    motor_driver.set_duty_ratio(kMotorDirectionSign * command.duty_ratio);
    if (!is_driver_enabled) {
        motor_driver.enable();
        is_driver_enabled = true;
    }
}

// Mode and fault changes on the console; the repeated lines are not logged again. Every mode
// line is followed by the active fault, so a mode line without one means the fault cleared.
void log_state_changes(const std::vector<std::string>& lines, std::string& last_mode,
                       std::string& last_fault) {
    bool has_mode_line{false};
    bool has_fault_line{false};
    for (const std::string& line : lines) {
        if (line.rfind("mode,", 0) == 0) {
            has_mode_line = true;
            if (line != last_mode) {
                ESP_LOGI(kLogTag, "%s", line.c_str());
                last_mode = line;
            }
        } else if (line.rfind("fault,", 0) == 0) {
            has_fault_line = true;
            if (line != last_fault) {
                ESP_LOGW(kLogTag, "%s", line.c_str());
                last_fault = line;
            }
        }
    }
    if (has_mode_line && !has_fault_line && !last_fault.empty()) {
        ESP_LOGI(kLogTag, "fault cleared");
        last_fault.clear();
    }
}

// 200 Hz: read the encoders, run the supervisor, drive the motor, hand telemetry to the server
void run_control_loop(void* argument) {
    Rig& rig = *static_cast<Rig*>(argument);
    bool is_driver_enabled{false};
    std::vector<std::string> broadcast_lines;
    std::string last_logged_mode;
    std::string last_logged_fault;
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        // Fixed rate: a late period is followed by an early one, so no period is lost
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kControlPeriodMs));

        std::int32_t cart_counts{0};
        std::int32_t pendulum_counts{0};
        LimitSwitchState limit_switches{};
        if constexpr (kIsRigSimulated) {
            cart_counts = rig.simulated_rig.cart_counts();
            pendulum_counts = rig.simulated_rig.pendulum_counts();
            limit_switches = rig.simulated_rig.limit_switches();
        } else {
            cart_counts = kCartEncoderSign * rig.cart_encoder.count();
            pendulum_counts =
                kPendulumEncoderSign * rig.pendulum_encoder.count() + kPendulumCountsPerHalfTurn;
            limit_switches = {rig.left_switch.update(), rig.right_switch.update()};
        }
        const PendulumState state =
            pendulum_state_estimator_update(&rig.estimator, cart_counts, pendulum_counts);

        MotorCommand command{};
        {
            const std::lock_guard<std::mutex> lock{rig.supervisor_mutex};
            command = rig.supervisor.step(state, limit_switches, broadcast_lines);
            rig.last_state = state;
        }
        if constexpr (kIsRigSimulated) {
            // The model takes the command; the real driver stays off
            rig.simulated_rig.advance(command, RIG_CONTROL_PERIOD_SECONDS);
        } else {
            apply_motor_command(rig.motor_driver, command, is_driver_enabled);
        }

        if (!broadcast_lines.empty()) {
            log_state_changes(broadcast_lines, last_logged_mode, last_logged_fault);
            rig.server->broadcast(std::move(broadcast_lines));
            broadcast_lines.clear();
        }
    }
}

// Every few seconds: Wi-Fi stations, WebSocket clients and lines received
void run_status_log(void* argument) {
    Rig& rig = *static_cast<Rig*>(argument);
    unsigned last_line_count{0};
    while (true) {
        wait_ms(kStatusLogPeriodMs);
        wifi_sta_list_t stations{};
        const int station_count = esp_wifi_ap_get_sta_list(&stations) == ESP_OK ? stations.num : -1;
        const unsigned line_count = rig.server->received_line_count();
        PendulumState state{};
        {
            const std::lock_guard<std::mutex> lock{rig.supervisor_mutex};
            state = rig.last_state;
        }
        ESP_LOGI(kLogTag,
                 "status: stations=%d websocket_clients=%d lines_received=%u (+%u) x=%.3f m "
                 "v=%.3f m/s angle=%.3f rad",
                 station_count, rig.server->client_count(), line_count, line_count - last_line_count,
                 static_cast<double>(state.cart_position_meters),
                 static_cast<double>(state.cart_velocity_meters_per_second),
                 static_cast<double>(state.pole_angle_radians));
        last_line_count = line_count;
    }
}

void start_control_loop(Rig& rig) {
    xTaskCreatePinnedToCore(&run_control_loop, "control", kControlTaskStackBytes, &rig,
                            kControlTaskPriority, &rig.control_task, kControlTaskCore);
}

} // namespace

extern "C" void app_main() { // ESP-IDF, firmware başladığında bu giriş fonksiyonunu çağırır.
    ESP_LOGI(kLogTag, "Firmware started%s", kIsRigSimulated ? " (simulated rig, motor off)" : "");

    const pendulum::firmware::MotorDriverPins motor_driver_pins{
        pendulum::firmware::pins::kMotorDriverForwardDrivePin,
        pendulum::firmware::pins::kMotorDriverReverseDrivePin,
        pendulum::firmware::pins::kMotorDriverForwardEnablePin,
        pendulum::firmware::pins::kMotorDriverReverseEnablePin,
    };

    if constexpr (kRunMotorBenchTest) {
        MotorDriver motor_driver{motor_driver_pins};
        run_motor_bench_test(motor_driver);
        return;
    }

    // Lives for the whole run; the tasks and callbacks keep pointers to it
    static Rig rig{motor_driver_pins};
    pendulum_state_estimator_reset(&rig.estimator);

    pendulum::firmware::start_wifi_access_point({
        kAccessPointSsid,
        kAccessPointPassword,
        kAccessPointChannel,
        kAccessPointMaxConnections,
        kAccessPointMaxTransmitPowerDbm,
    });

    static WebSocketServer server{
        [] {
            const std::lock_guard<std::mutex> lock{rig.supervisor_mutex};
            rig.supervisor.on_client_connected();
        },
        [](const std::string& line) {
            std::string reply;
            {
                const std::lock_guard<std::mutex> lock{rig.supervisor_mutex};
                reply = rig.supervisor.handle_line(line);
            }
            // Every command and its answer on the console; heartbeats only show in the status line
            if (!reply.empty()) {
                ESP_LOGI(kLogTag, "command: %s -> %s", line.c_str(), reply.c_str());
            }
            return reply;
        },
    };
    rig.server = &server;
    server.start(kWebSocketPort, kWebSocketPath);

    start_control_loop(rig);
    xTaskCreatePinnedToCore(&run_status_log, "status", 3072, &rig, tskIDLE_PRIORITY + 1, nullptr, 0);
    ESP_LOGI(kLogTag, "Control loop running every %u ms", static_cast<unsigned>(kControlPeriodMs));
}

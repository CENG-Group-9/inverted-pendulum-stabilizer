#include "state_controller.h"

#include "control_config.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"state"};
constexpr UBaseType_t kCommandQueueLength{16};
constexpr std::uint32_t kTaskStackBytes{4096};
constexpr UBaseType_t kTaskPriority{configMAX_PRIORITIES - 2};
// Kontrol döngüsü çekirdek 1'de çalışır; Wi-Fi, iletişim ve sistem görevleri çekirdek 0'da kalır
constexpr BaseType_t kTaskCore{1};
constexpr float kMicrosecondsPerSecond{1000000.0F};

} // namespace

StateController::StateController(const QuadratureEncoder& cart_encoder, const QuadratureEncoder& pendulum_encoder,
                                 ControlCore& control_core, const MotorController& motor_feedback,
                                 StateStream& state_stream)
    : cart_encoder_{cart_encoder},
      pendulum_encoder_{pendulum_encoder},
      control_core_{control_core},
      motor_feedback_{motor_feedback},
      state_stream_{state_stream},
      command_queue_{xQueueCreate(kCommandQueueLength, sizeof(CommandRequest))} {}

StateController::~StateController() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
    if (command_queue_ != nullptr) {
        vQueueDelete(command_queue_);
    }
}

void StateController::start() {
    if (command_queue_ == nullptr) {
        ESP_LOGE(kLogTag, "Command queue could not be created; state controller not started");
        return;
    }
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "state", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "State controller task could not be created");
    }
}

bool StateController::post_command(const CommandRequest& request) {
    return command_queue_ != nullptr && xQueueSend(command_queue_, &request, 0) == pdTRUE;
}

void StateController::task_entry(void* argument) {
    static_cast<StateController*>(argument)->run();
}

void StateController::run() {
    // Döngü takılırsa görev watchdog'u sistemi yeniden başlatır; Motor Controller ise motoru çok daha önce keser
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    last_step_microseconds_ = esp_timer_get_time();
    TickType_t last_wake_ticks{xTaskGetTickCount()};
    for (;;) {
        vTaskDelayUntil(&last_wake_ticks, pdMS_TO_TICKS(config::kControlPeriodMs));
        run_one_step();
        ESP_ERROR_CHECK(esp_task_wdt_reset());
    }
}

void StateController::run_one_step() {
    const std::int64_t now_microseconds{esp_timer_get_time()};
    const float elapsed_seconds{static_cast<float>(now_microseconds - last_step_microseconds_) /
                                kMicrosecondsPerSecond};
    last_step_microseconds_ = now_microseconds;

    const auto cart_count{cart_encoder_.count()};
    const auto pendulum_count{pendulum_encoder_.count()};
    const bool has_sensor_failure{!cart_count.has_value() || !pendulum_count.has_value()};
    if (!has_sensor_failure) {
        last_cart_count_ = *cart_count;
        last_pendulum_count_ = *pendulum_count;
    }

    // Adım başına tek komut işlenir; kalanlar sonraki adımlara kalır (5 ms)
    CommandRequest request{OperatorCommand::None, 0, false, CommandSource::Pc};
    const bool has_command{xQueueReceive(command_queue_, &request, 0) == pdTRUE};

    const bool has_loop_overrun{elapsed_seconds > config::kControlPeriodSeconds * config::kLoopOverrunFactor};
    if (has_loop_overrun) {
        ++overrun_count_;
    }

    const ControlOutputs outputs{control_core_.step(ControlInputs{
        last_cart_count_, last_pendulum_count_,
        IndexReading{pendulum_encoder_.index_event_count(), pendulum_encoder_.index_count()},
        motor_feedback_.applied_duty_ratio(), request.command, has_loop_overrun, has_sensor_failure,
        elapsed_seconds})};

    if (has_command && request.command == OperatorCommand::Start) {
        last_start_rejection_ = outputs.start_rejection;
    }

    StateSample sample{};
    sample.sequence = ++sequence_;
    sample.timestamp_microseconds = now_microseconds;
    sample.outputs = outputs;
    sample.has_handled_command = has_command;
    sample.handled_command = HandledCommand{request, outputs.start_rejection, outputs.mode};
    sample.last_start_rejection = last_start_rejection_;
    sample.overrun_count = overrun_count_;
    sample.cart_encoder =
        make_diagnostics(cart_encoder_, last_cart_count_, previous_cart_pin_levels_, cart_pin_toggle_counts_);
    sample.pendulum_encoder = make_diagnostics(pendulum_encoder_, last_pendulum_count_,
                                               previous_pendulum_pin_levels_, pendulum_pin_toggle_counts_);
    sample.applied_duty_ratio = motor_feedback_.applied_duty_ratio();
    sample.is_motor_enabled = motor_feedback_.is_motor_enabled();

    state_stream_.publish(sample);
}

EncoderDiagnostics StateController::make_diagnostics(const QuadratureEncoder& encoder, std::int32_t raw_count,
                                                     std::uint8_t& previous_pin_levels,
                                                     std::uint32_t (&toggle_counts)[3]) const {
    const std::uint8_t pin_levels{encoder.pin_levels()};
    const std::uint8_t changed_pin_levels{static_cast<std::uint8_t>(pin_levels ^ previous_pin_levels)};
    previous_pin_levels = pin_levels;
    for (std::uint8_t pin_index{0}; pin_index < 3; ++pin_index) {
        if ((changed_pin_levels >> pin_index) & 1U) {
            ++toggle_counts[pin_index];
        }
    }
    return EncoderDiagnostics{raw_count, pin_levels, {toggle_counts[0], toggle_counts[1], toggle_counts[2]},
                              encoder.index_event_count()};
}

} // namespace pendulum::firmware

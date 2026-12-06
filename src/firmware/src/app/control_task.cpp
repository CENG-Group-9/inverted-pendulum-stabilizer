#include "app/control_task.h"

#include "config/control_config.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"control"};
constexpr UBaseType_t kCommandQueueLength{8};
constexpr std::uint32_t kTaskStackBytes{4096};
constexpr UBaseType_t kTaskPriority{configMAX_PRIORITIES - 2};
// Kontrol döngüsü çekirdek 1'de çalışır; konsol ve sistem görevleri çekirdek 0'da kalır
constexpr BaseType_t kTaskCore{1};
constexpr float kMicrosecondsPerSecond{1000000.0F};

} // namespace

ControlTask::ControlTask(MotorDriver& motor_driver, const QuadratureEncoder& cart_encoder,
                         const QuadratureEncoder& pendulum_encoder, ControlCore& control_core)
    : motor_driver_{motor_driver},
      cart_encoder_{cart_encoder},
      pendulum_encoder_{pendulum_encoder},
      control_core_{control_core},
      command_queue_{xQueueCreate(kCommandQueueLength, sizeof(OperatorCommand))} {
    snapshot_.outputs.mode = ControlMode::Disarmed;
    snapshot_.outputs.fault = ControlFault::None;
    snapshot_.outputs.safety_fault = SafetyFault::None;
    snapshot_.outputs.start_rejection = StartRejection::None;
    snapshot_.last_start_rejection = StartRejection::None;
}

ControlTask::~ControlTask() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
    if (command_queue_ != nullptr) {
        vQueueDelete(command_queue_);
    }
}

void ControlTask::start() {
    if (command_queue_ == nullptr) {
        ESP_LOGE(kLogTag, "Command queue could not be created; control task not started");
        return;
    }
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "control", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "Control task could not be created");
    }
}

bool ControlTask::post_command(OperatorCommand command) {
    return command_queue_ != nullptr && xQueueSend(command_queue_, &command, 0) == pdTRUE;
}

ControlSnapshot ControlTask::snapshot() const {
    portENTER_CRITICAL(&snapshot_lock_);
    const ControlSnapshot copy{snapshot_};
    portEXIT_CRITICAL(&snapshot_lock_);
    return copy;
}

void ControlTask::task_entry(void* argument) {
    static_cast<ControlTask*>(argument)->run();
}

void ControlTask::run() {
    // Döngü takılırsa görev watchdog'u sistemi yeniden başlatır; sürücü kapalı açılır
    ESP_ERROR_CHECK(esp_task_wdt_add(nullptr));

    last_step_microseconds_ = esp_timer_get_time();
    TickType_t last_wake_ticks{xTaskGetTickCount()};
    for (;;) {
        vTaskDelayUntil(&last_wake_ticks, pdMS_TO_TICKS(config::kControlPeriodMs));
        run_one_step();
        ESP_ERROR_CHECK(esp_task_wdt_reset());
    }
}

void ControlTask::run_one_step() {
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

    OperatorCommand command{OperatorCommand::None};
    static_cast<void>(xQueueReceive(command_queue_, &command, 0));

    const bool has_loop_overrun{elapsed_seconds > config::kControlPeriodSeconds * config::kLoopOverrunFactor};

    const ControlOutputs outputs{control_core_.step(ControlInputs{
        last_cart_count_, last_pendulum_count_,
        IndexReading{pendulum_encoder_.index_event_count(), pendulum_encoder_.index_count()},
        motor_driver_.applied_duty_ratio(), command, has_loop_overrun, has_sensor_failure, elapsed_seconds})};

    apply_to_motor(outputs, elapsed_seconds);

    const EncoderDiagnostics cart_diagnostics{
        make_diagnostics(cart_encoder_, last_cart_count_, previous_cart_pin_levels_, cart_pin_toggle_counts_)};
    const EncoderDiagnostics pendulum_diagnostics{make_diagnostics(
        pendulum_encoder_, last_pendulum_count_, previous_pendulum_pin_levels_, pendulum_pin_toggle_counts_)};

    portENTER_CRITICAL(&snapshot_lock_);
    snapshot_.outputs = outputs;
    snapshot_.cart_encoder = cart_diagnostics;
    snapshot_.pendulum_encoder = pendulum_diagnostics;
    snapshot_.applied_duty_ratio = motor_driver_.applied_duty_ratio();
    snapshot_.is_motor_enabled = motor_driver_.is_enabled();
    if (command == OperatorCommand::Start) {
        snapshot_.last_start_rejection = outputs.start_rejection;
    }
    if (has_loop_overrun) {
        ++snapshot_.overrun_count;
    }
    portEXIT_CRITICAL(&snapshot_lock_);
}

EncoderDiagnostics ControlTask::make_diagnostics(const QuadratureEncoder& encoder, std::int32_t raw_count,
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

void ControlTask::apply_to_motor(const ControlOutputs& outputs, float elapsed_seconds) {
    if (!outputs.motor_enabled) {
        // Sürücü yalnızca açıksa kapatılır; her adımda EN pinine dokunulmaz
        if (motor_driver_.is_enabled()) {
            motor_driver_.disable();
        }
        return;
    }
    if (!motor_driver_.is_enabled()) {
        motor_driver_.enable();
    }
    motor_driver_.set_target_duty_ratio(outputs.target_duty_ratio);
    motor_driver_.update(elapsed_seconds);
}

} // namespace pendulum::firmware

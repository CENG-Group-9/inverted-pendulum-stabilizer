#include "state_controller.h"


#include "control_config.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

// ==== QuadratureEncoder (PCNT) ====

namespace pendulum::firmware {

namespace {

// PCNT sayacı taşarsa sürücü yazılımda biriktirir; sınırlar sadece taşma noktasıdır
constexpr int kCounterHighLimit{30000};
constexpr int kCounterLowLimit{-30000};
// 10 mikrosaniyeden kısa darbeler gürültü sayılır; gerçek darbeler bundan çok uzundur
constexpr std::uint32_t kGlitchFilterNanoseconds{10000};

void configure_channel(pcnt_unit_handle_t unit, gpio_num_t edge_pin, gpio_num_t level_pin,
                       bool is_channel_a, pcnt_channel_handle_t& channel) {
    pcnt_chan_config_t config{};
    config.edge_gpio_num = edge_pin;
    config.level_gpio_num = level_pin;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &config, &channel));

    // A kanalı ve B kanalı zıt eylemlerle çalışır; bu çift yön algılamayı sağlar
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(
        channel,
        is_channel_a ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        is_channel_a ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
}

// Z için GPIO kesme servisi tek sefer kurulur; zaten kuruluysa sorun değildir
void install_gpio_interrupt_service() {
    const esp_err_t result{gpio_install_isr_service(0)};
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(result);
    }
}

} // namespace

// Z darbesinin düşen kenarında (NPN çıkışı iletime geçerken) o anki sayım kaydedilir
void IRAM_ATTR QuadratureEncoder::index_interrupt_handler(void* argument) {
    auto* const encoder{static_cast<QuadratureEncoder*>(argument)};
    int raw_count{0};
    if (pcnt_unit_get_count(encoder->unit_, &raw_count) == ESP_OK) {
        encoder->index_count_.store(static_cast<std::int32_t>(raw_count), std::memory_order_relaxed);
        encoder->index_event_count_.fetch_add(1U, std::memory_order_release);
    }
}

QuadratureEncoder::QuadratureEncoder(const QuadratureEncoderPins& pins) : pins_{pins}, index_pin_{pins.index} {
    pcnt_unit_config_t unit_config{};
    unit_config.low_limit = kCounterLowLimit;
    unit_config.high_limit = kCounterHighLimit;
    unit_config.flags.accum_count = 1;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &unit_));

    pcnt_glitch_filter_config_t filter_config{};
    filter_config.max_glitch_ns = kGlitchFilterNanoseconds;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit_, &filter_config));

    configure_channel(unit_, pins.channel_a, pins.channel_b, true, channel_a_);
    configure_channel(unit_, pins.channel_b, pins.channel_a, false, channel_b_);

    // Çıkışlar açık kollektör olabilir; pull-up sinyalin havada kalmasını önler
    ESP_ERROR_CHECK(gpio_pullup_en(pins.channel_a));
    ESP_ERROR_CHECK(gpio_pullup_en(pins.channel_b));

    ESP_ERROR_CHECK(pcnt_unit_enable(unit_));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit_));
    ESP_ERROR_CHECK(pcnt_unit_start(unit_));

    if (index_pin_ != GPIO_NUM_NC) {
        gpio_config_t index_config{};
        index_config.pin_bit_mask = 1ULL << static_cast<std::uint32_t>(index_pin_);
        index_config.mode = GPIO_MODE_INPUT;
        index_config.pull_up_en = GPIO_PULLUP_ENABLE;
        index_config.intr_type = GPIO_INTR_NEGEDGE;
        ESP_ERROR_CHECK(gpio_config(&index_config));
        install_gpio_interrupt_service();
        ESP_ERROR_CHECK(gpio_isr_handler_add(index_pin_, index_interrupt_handler, this));
    }
}

QuadratureEncoder::~QuadratureEncoder() {
    if (index_pin_ != GPIO_NUM_NC) {
        ESP_ERROR_CHECK(gpio_isr_handler_remove(index_pin_));
    }
    ESP_ERROR_CHECK(pcnt_unit_stop(unit_));
    ESP_ERROR_CHECK(pcnt_unit_disable(unit_));
    ESP_ERROR_CHECK(pcnt_del_channel(channel_a_));
    ESP_ERROR_CHECK(pcnt_del_channel(channel_b_));
    ESP_ERROR_CHECK(pcnt_del_unit(unit_));
}

std::optional<std::int32_t> QuadratureEncoder::count() const {
    int raw_count{0};
    if (pcnt_unit_get_count(unit_, &raw_count) != ESP_OK) {
        return std::nullopt;
    }
    return static_cast<std::int32_t>(raw_count);
}

std::uint8_t QuadratureEncoder::pin_levels() const {
    const int level_a{gpio_get_level(pins_.channel_a)};
    const int level_b{gpio_get_level(pins_.channel_b)};
    const int level_index{pins_.index == GPIO_NUM_NC ? 0 : gpio_get_level(pins_.index)};
    return static_cast<std::uint8_t>(level_a | (level_b << 1) | (level_index << 2));
}

std::uint32_t QuadratureEncoder::index_event_count() const {
    return index_event_count_.load(std::memory_order_acquire);
}

std::int32_t QuadratureEncoder::index_count() const {
    return index_count_.load(std::memory_order_relaxed);
}

} // namespace pendulum::firmware

// ==== StateStream ====

namespace pendulum::firmware {

StateStream::~StateStream() {
    for (std::size_t index{0}; index < subscriber_count_; ++index) {
        vQueueDelete(queues_[index]);
    }
}

QueueHandle_t StateStream::subscribe(UBaseType_t length) {
    if (subscriber_count_ == kMaxSubscribers || length == 0) {
        return nullptr;
    }
    const QueueHandle_t queue{xQueueCreate(length, sizeof(StateSample))};
    if (queue == nullptr) {
        return nullptr;
    }
    queues_[subscriber_count_] = queue;
    is_mailbox_[subscriber_count_] = length == 1;
    ++subscriber_count_;
    return queue;
}

void StateStream::publish(const StateSample& sample) {
    for (std::size_t index{0}; index < subscriber_count_; ++index) {
        const QueueHandle_t queue{queues_[index]};
        if (is_mailbox_[index]) {
            static_cast<void>(xQueueOverwrite(queue, &sample));
            continue;
        }
        if (xQueueSend(queue, &sample, 0) != pdTRUE) {
            // Dolu kuyrukta en eski örnek atılır; en yeni örnek her zaman yer bulur
            StateSample dropped{};
            static_cast<void>(xQueueReceive(queue, &dropped, 0));
            static_cast<void>(xQueueSend(queue, &sample, 0));
        }
    }
}

} // namespace pendulum::firmware

// ==== StateController ====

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

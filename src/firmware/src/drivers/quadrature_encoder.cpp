#include "drivers/quadrature_encoder.h"

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_rom_sys.h"

namespace pendulum::firmware {

namespace {

// PCNT sayacı taşarsa sürücü yazılımda biriktirir; sınırlar sadece taşma noktasıdır
constexpr int kCounterHighLimit{30000};
constexpr int kCounterLowLimit{-30000};
// 10 mikrosaniyeden kısa darbeler gürültü sayılır; gerçek darbeler bundan çok uzundur
constexpr std::uint32_t kGlitchFilterNanoseconds{10000};
// Pull-up açıldıktan sonra hatların yükselip filtreden geçmesi için beklenen süre
constexpr std::uint32_t kInputSettleMicroseconds{1000};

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
    // Hatlar oturmadan sayaç sıfırlanırsa pull-up'ın yükselen kenarları sahte sayım olarak eklenir
    esp_rom_delay_us(kInputSettleMicroseconds);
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

#include "quadrature_encoder.h"

#include "esp_err.h"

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

} // namespace

QuadratureEncoder::QuadratureEncoder(const QuadratureEncoderPins& pins) {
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
}

QuadratureEncoder::~QuadratureEncoder() {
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

} // namespace pendulum::firmware

#include "quadrature_encoder.h"

#include "esp_err.h"

namespace pendulum::firmware {

namespace {

// Watch points at the counter limits let the driver accumulate overflows
constexpr int kCounterHighLimit{30000};
constexpr int kCounterLowLimit{-30000};
// Pulses shorter than this are noise; the fastest real edge spacing is far longer
constexpr std::uint32_t kGlitchFilterNanoseconds{1000};

pcnt_channel_handle_t add_channel(pcnt_unit_handle_t unit, gpio_num_t edge_pin, gpio_num_t level_pin) {
    pcnt_chan_config_t config{};
    config.edge_gpio_num = edge_pin;
    config.level_gpio_num = level_pin;
    pcnt_channel_handle_t channel{nullptr};
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &config, &channel));
    return channel;
}

} // namespace

QuadratureEncoder::QuadratureEncoder(gpio_num_t channel_a_pin, gpio_num_t channel_b_pin) {
    pcnt_unit_config_t unit_config{};
    unit_config.high_limit = kCounterHighLimit;
    unit_config.low_limit = kCounterLowLimit;
    unit_config.flags.accum_count = 1;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &unit_));

    pcnt_glitch_filter_config_t filter_config{};
    filter_config.max_glitch_ns = kGlitchFilterNanoseconds;
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit_, &filter_config));

    // Channel A counts edges of A with B as direction, channel B the other way round
    pcnt_channel_handle_t channel_a = add_channel(unit_, channel_a_pin, channel_b_pin);
    pcnt_channel_handle_t channel_b = add_channel(unit_, channel_b_pin, channel_a_pin);
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(channel_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(channel_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // The Omron encoder has open collector outputs; the internal pull-ups keep idle lines high
    ESP_ERROR_CHECK(gpio_set_pull_mode(channel_a_pin, GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode(channel_b_pin, GPIO_PULLUP_ONLY));

    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit_, kCounterHighLimit));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit_, kCounterLowLimit));
    ESP_ERROR_CHECK(pcnt_unit_enable(unit_));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit_));
    ESP_ERROR_CHECK(pcnt_unit_start(unit_));
}

std::int32_t QuadratureEncoder::count() const {
    int value{0};
    ESP_ERROR_CHECK(pcnt_unit_get_count(unit_, &value));
    return static_cast<std::int32_t>(value);
}

} // namespace pendulum::firmware

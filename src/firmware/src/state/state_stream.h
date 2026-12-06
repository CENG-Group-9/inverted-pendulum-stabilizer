#pragma once

#include <array>
#include <cstddef>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "state_sample.h"

namespace pendulum::firmware {

// State Controller'dan abonelere giden "state stream".
// Her abonenin kendi kuyruğu vardır; yayın hiçbir zaman beklemez, yavaş abone kontrol döngüsünü yavaşlatamaz.
class StateStream final {
public:
    StateStream() = default;
    ~StateStream();

    StateStream(const StateStream&) = delete;
    StateStream& operator=(const StateStream&) = delete;
    StateStream(StateStream&&) = delete;
    StateStream& operator=(StateStream&&) = delete;

    // Görevler başlamadan önce çağrılmalıdır (abone listesi kilitsizdir).
    // length == 1: posta kutusu, her zaman en son örnek kalır (motor için).
    // length > 1: kuyruk dolarsa en eski örnek atılır (iletişim için).
    // Kuyruk açılamazsa nullptr döner.
    [[nodiscard]] QueueHandle_t subscribe(UBaseType_t length);

    void publish(const StateSample& sample);

private:
    static constexpr std::size_t kMaxSubscribers{4};

    std::array<QueueHandle_t, kMaxSubscribers> queues_{};
    std::array<bool, kMaxSubscribers> is_mailbox_{};
    std::size_t subscriber_count_{0};
};

} // namespace pendulum::firmware

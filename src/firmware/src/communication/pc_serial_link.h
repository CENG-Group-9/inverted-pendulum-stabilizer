#pragma once

#include <cstddef>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "text_link.h"
#include "wire_protocol.h"

namespace pendulum::firmware {

// PC bağlantısı: DevKitC-1'in "UART" USB portu (CP2102, UART0, 115200).
// Konsol ile aynı port: ESP_LOG satırları da buradan çıkar; PC GUI sayı ile başlamayan satırları yok sayar.
class PcSerialLink final : public ITextLink {
public:
    explicit PcSerialLink(ILineSink& line_sink);
    ~PcSerialLink() override;

    PcSerialLink(const PcSerialLink&) = delete;
    PcSerialLink& operator=(const PcSerialLink&) = delete;
    PcSerialLink(PcSerialLink&&) = delete;
    PcSerialLink& operator=(PcSerialLink&&) = delete;

    void start();

    void send(std::string_view text) override;
    // USB seri bağlantısının açık olup olmadığı anlaşılamaz; her zaman gönderilir
    [[nodiscard]] bool is_connected() const override;

private:
    static void task_entry(void* argument);
    void run();

    ILineSink& line_sink_;
    TaskHandle_t task_handle_{nullptr};
    char line_buffer_[protocol::kMaxLineLength + 1]{};
    std::size_t line_length_{0};
    bool is_line_too_long_{false};
};

} // namespace pendulum::firmware

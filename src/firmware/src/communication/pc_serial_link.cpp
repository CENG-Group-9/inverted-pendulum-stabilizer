#include "pc_serial_link.h"

#include <cstdio>

#include "esp_log.h"

namespace pendulum::firmware {

namespace {

constexpr const char* kLogTag{"pc_link"};
constexpr std::uint32_t kTaskStackBytes{4096};
constexpr UBaseType_t kTaskPriority{2};
constexpr BaseType_t kTaskCore{0};
// Konsol okuması bloklamaz; gelen bayt yoksa bu kadar beklenir
constexpr std::uint32_t kPollPeriodMs{5};

} // namespace

PcSerialLink::PcSerialLink(ILineSink& line_sink) : line_sink_{line_sink} {}

PcSerialLink::~PcSerialLink() {
    if (task_handle_ != nullptr) {
        vTaskDelete(task_handle_);
    }
}

void PcSerialLink::start() {
    const BaseType_t result{
        xTaskCreatePinnedToCore(task_entry, "pc_link", kTaskStackBytes, this, kTaskPriority, &task_handle_, kTaskCore)};
    if (result != pdPASS) {
        task_handle_ = nullptr;
        ESP_LOGE(kLogTag, "PC link task could not be created");
    }
}

void PcSerialLink::send(std::string_view text) {
    // stdout kilitlidir: satır ESP_LOG çıktısıyla karışmaz
    std::fwrite(text.data(), 1, text.size(), stdout);
    std::fflush(stdout);
}

bool PcSerialLink::is_connected() const {
    return true;
}

void PcSerialLink::task_entry(void* argument) {
    static_cast<PcSerialLink*>(argument)->run();
}

void PcSerialLink::run() {
    for (;;) {
        const int character{std::getchar()};
        if (character == EOF) {
            vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
            continue;
        }
        if (character == '\n' || character == '\r') {
            if (!is_line_too_long_ && line_length_ > 0) {
                line_sink_.on_line(CommandSource::Pc, std::string_view{line_buffer_, line_length_});
            }
            line_length_ = 0;
            is_line_too_long_ = false;
            continue;
        }
        // Çok uzun satır sonuna kadar atılır; yarım satır komut sayılmaz
        if (line_length_ >= protocol::kMaxLineLength) {
            is_line_too_long_ = true;
            continue;
        }
        line_buffer_[line_length_++] = static_cast<char>(character);
    }
}

} // namespace pendulum::firmware

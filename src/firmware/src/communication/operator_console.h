#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "state_controller.h"

namespace pendulum::firmware {

// USB seri konsolundan tuşla komut alır ve renkli durum yazar (config::PcLinkMode::BenchConsole).
// Bu yalnızca bench arayüzüdür, GUI protokolü değildir; durumu state stream'den okur.
class OperatorConsole final {
public:
    // state_mailbox: StateStream::subscribe(1) ile açılmış posta kutusu
    OperatorConsole(StateController& state_controller, QueueHandle_t state_mailbox);
    ~OperatorConsole();

    OperatorConsole(const OperatorConsole&) = delete;
    OperatorConsole& operator=(const OperatorConsole&) = delete;
    OperatorConsole(OperatorConsole&&) = delete;
    OperatorConsole& operator=(OperatorConsole&&) = delete;

    void start();

private:
    static void task_entry(void* argument);
    void run();
    enum class EscapeState { None, GotEscape, GotBracket };

    void handle_character(int character);
    void handle_arrow_key(int final_character);
    [[nodiscard]] bool post_command_checked(OperatorCommand command);
    void post_and_report(OperatorCommand command);
    void print_help() const;
    void print_status();
    [[nodiscard]] StateSample latest_sample() const;

    StateController& state_controller_;
    QueueHandle_t state_mailbox_;
    TaskHandle_t task_handle_{nullptr};
    EscapeState escape_state_{EscapeState::None};
    std::int32_t previous_cart_count_{0};
    std::int32_t previous_pendulum_count_{0};
};

} // namespace pendulum::firmware

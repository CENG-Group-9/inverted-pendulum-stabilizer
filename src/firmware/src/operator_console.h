#pragma once

#include "control_task.h"

namespace pendulum::firmware {

// USB seri konsolundan komut alır ve durumu yazar; kontrol döngüsünün parçası değildir.
// Bu yalnızca geçici bir bench arayüzüdür, GUI protokolü değildir.
class OperatorConsole final {
public:
    explicit OperatorConsole(ControlTask& control_task);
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

    ControlTask& control_task_;
    TaskHandle_t task_handle_{nullptr};
    EscapeState escape_state_{EscapeState::None};
    std::int32_t previous_cart_count_{0};
    std::int32_t previous_pendulum_count_{0};
};

} // namespace pendulum::firmware

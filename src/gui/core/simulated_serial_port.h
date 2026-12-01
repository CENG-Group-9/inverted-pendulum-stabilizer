#pragma once
#include <functional>
#include <optional>
#include <string>

#include "core/cart_pole_simulator.h"
#include "core/line_splitter.h"
#include "core/serial_port.h"

namespace pendulum::gui {
// Name that selects the built-in simulator instead of a real serial port.
inline constexpr const char* kSimulationPortName = "Simulation";

// ISerialPort backed by CartPoleSimulator: it speaks the device's text lines, so the real
// PendulumLink parsing path runs unchanged. Simulated time follows the injected clock in fixed
// 20 ms ticks, advanced whenever the port is read or written.
class SimulatedSerialPort final : public ISerialPort {
  public:
    using Clock = std::function<double()>; // seconds, monotonic

    explicit SimulatedSerialPort(Clock clock);

    // Only kSimulationPortName opens; a fresh simulator starts hanging at rest in idle.
    [[nodiscard]] bool open(const std::string& device_path) override;
    void close() override;
    [[nodiscard]] bool is_open() const override { return is_open_; }
    [[nodiscard]] std::optional<std::size_t> read_some(std::span<char> buffer,
                                                       double timeout_seconds) override;
    [[nodiscard]] bool write_all(std::string_view bytes) override;

    [[nodiscard]] const CartPoleSimulator& simulator() const { return simulator_; }

  private:
    void advance_to_now();
    void queue_tick_output();
    void queue_mode_and_fault_changes();
    void handle_line(const std::string& line);

    Clock clock_;
    CartPoleSimulator simulator_;
    LineSplitter incoming_lines_;
    std::string outgoing_bytes_;
    double last_tick_seconds_{0.0};
    std::optional<PendulumMode> last_reported_mode_;
    std::optional<std::string> last_reported_fault_;
    bool is_open_{false};
};
} // namespace pendulum::gui

#pragma once
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "core/serial_port.h"
#include "core/simulated_serial_port.h"

namespace pendulum::gui {
// Opens the built-in simulator for kSimulationPortName and the real port for any other name.
class RoutingSerialPort final : public ISerialPort {
  public:
    RoutingSerialPort(std::unique_ptr<ISerialPort> hardware_port,
                      std::unique_ptr<ISerialPort> simulated_port)
        : hardware_port_{std::move(hardware_port)}, simulated_port_{std::move(simulated_port)} {}

    [[nodiscard]] bool open(const std::string& device_path) override {
        close();
        ISerialPort* chosen_port =
            device_path == kSimulationPortName ? simulated_port_.get() : hardware_port_.get();
        if (chosen_port == nullptr || !chosen_port->open(device_path)) {
            return false;
        }
        active_port_ = chosen_port;
        return true;
    }

    void close() override {
        if (active_port_ != nullptr) {
            active_port_->close();
            active_port_ = nullptr;
        }
    }

    [[nodiscard]] bool is_open() const override {
        return active_port_ != nullptr && active_port_->is_open();
    }

    [[nodiscard]] std::optional<std::size_t> read_some(std::span<char> buffer,
                                                       double timeout_seconds) override {
        if (active_port_ == nullptr) {
            return std::nullopt;
        }
        return active_port_->read_some(buffer, timeout_seconds);
    }

    [[nodiscard]] bool write_all(std::string_view bytes) override {
        return active_port_ != nullptr && active_port_->write_all(bytes);
    }

  private:
    std::unique_ptr<ISerialPort> hardware_port_;
    std::unique_ptr<ISerialPort> simulated_port_;
    ISerialPort* active_port_{nullptr}; // observes one of the two ports above
};
} // namespace pendulum::gui

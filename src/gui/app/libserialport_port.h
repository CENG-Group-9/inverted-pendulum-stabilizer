#pragma once
#include <string>
#include <vector>

#include "core/serial_port.h"

struct sp_port;

namespace pendulum::gui {
inline constexpr int kSerialBaudRate = 115200;

// ISerialPort over libserialport: 115200 8N1, read and write; reads never block the UI thread.
class LibSerialPort final : public ISerialPort {
  public:
    LibSerialPort() = default;
    ~LibSerialPort() override;

    [[nodiscard]] bool open(const std::string& device_path) override;
    void close() override;
    [[nodiscard]] bool is_open() const override;
    [[nodiscard]] std::optional<std::size_t> read_some(std::span<char> buffer,
                                                       double timeout_seconds) override;
    [[nodiscard]] bool write_all(std::string_view bytes) override;

  private:
    sp_port* port_{nullptr};
};

// Names of the serial ports present now (e.g. "COM3", "/dev/ttyUSB0"); empty when none.
[[nodiscard]] std::vector<std::string> list_serial_port_names();
} // namespace pendulum::gui

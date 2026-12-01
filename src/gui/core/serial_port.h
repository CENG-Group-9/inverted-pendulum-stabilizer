#pragma once
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace pendulum::gui {
// The USB serial link to the rig; the real one wraps libserialport, tests use a fake.
class ISerialPort {
  public:
    ISerialPort() = default;
    ISerialPort(const ISerialPort&) = delete;
    ISerialPort& operator=(const ISerialPort&) = delete;
    ISerialPort(ISerialPort&&) = delete;
    ISerialPort& operator=(ISerialPort&&) = delete;
    virtual ~ISerialPort() = default;

    [[nodiscard]] virtual bool open(const std::string& device_path) = 0;
    virtual void close() = 0;
    [[nodiscard]] virtual bool is_open() const = 0;

    // Bytes read (0 on timeout); nullopt when the port failed or was unplugged.
    [[nodiscard]] virtual std::optional<std::size_t> read_some(std::span<char> buffer,
                                                               double timeout_seconds) = 0;

    // False when not every byte was written.
    [[nodiscard]] virtual bool write_all(std::string_view bytes) = 0;
};
} // namespace pendulum::gui

#include "libserialport_port.h"

#include <cmath>

#include <libserialport.h>

namespace pendulum::gui {
namespace {
constexpr unsigned int kWriteTimeoutMilliseconds = 50;
constexpr double kMillisecondsPerSecond = 1000.0;
constexpr int kDataBits = 8;
} // namespace

LibSerialPort::~LibSerialPort() {
    close();
}

bool LibSerialPort::open(const std::string& device_path) {
    close();
    sp_port* new_port{nullptr};
    if (sp_get_port_by_name(device_path.c_str(), &new_port) != SP_OK) {
        return false;
    }
    if (sp_open(new_port, SP_MODE_READ_WRITE) != SP_OK) {
        sp_free_port(new_port);
        return false;
    }
    const bool is_configured = sp_set_baudrate(new_port, kSerialBaudRate) == SP_OK &&
                               sp_set_bits(new_port, kDataBits) == SP_OK &&
                               sp_set_parity(new_port, SP_PARITY_NONE) == SP_OK &&
                               sp_set_stopbits(new_port, 1) == SP_OK &&
                               sp_set_flowcontrol(new_port, SP_FLOWCONTROL_NONE) == SP_OK;
    if (!is_configured) {
        sp_close(new_port);
        sp_free_port(new_port);
        return false;
    }
    // DTR/RTS low so an auto-reset board is not reset by the open; drop bytes from before.
    [[maybe_unused]] const enum sp_return dtr_result = sp_set_dtr(new_port, SP_DTR_OFF);
    [[maybe_unused]] const enum sp_return rts_result = sp_set_rts(new_port, SP_RTS_OFF);
    [[maybe_unused]] const enum sp_return flush_result = sp_flush(new_port, SP_BUF_INPUT);
    port_ = new_port;
    return true;
}

void LibSerialPort::close() {
    if (port_ == nullptr) {
        return;
    }
    sp_close(port_);
    sp_free_port(port_);
    port_ = nullptr;
}

bool LibSerialPort::is_open() const {
    return port_ != nullptr;
}

std::optional<std::size_t> LibSerialPort::read_some(std::span<char> buffer,
                                                    double timeout_seconds) {
    if (port_ == nullptr) {
        return std::nullopt;
    }
    if (buffer.empty()) {
        return std::size_t{0};
    }
    const auto timeout_milliseconds =
        static_cast<unsigned int>(std::lround(timeout_seconds * kMillisecondsPerSecond));
    const int byte_count =
        timeout_milliseconds == 0
            ? sp_nonblocking_read(port_, buffer.data(), buffer.size())
            : sp_blocking_read(port_, buffer.data(), buffer.size(), timeout_milliseconds);
    if (byte_count < 0) {
        return std::nullopt; // port error or cable unplugged
    }
    return static_cast<std::size_t>(byte_count);
}

bool LibSerialPort::write_all(std::string_view bytes) {
    if (port_ == nullptr) {
        return false;
    }
    if (bytes.empty()) {
        return true;
    }
    const int written_count =
        sp_blocking_write(port_, bytes.data(), bytes.size(), kWriteTimeoutMilliseconds);
    return written_count >= 0 && static_cast<std::size_t>(written_count) == bytes.size();
}

std::vector<std::string> list_serial_port_names() {
    std::vector<std::string> port_names;
    sp_port** port_list{nullptr};
    if (sp_list_ports(&port_list) != SP_OK) {
        return port_names;
    }
    for (std::size_t index = 0; port_list[index] != nullptr; ++index) {
        const char* port_name = sp_get_port_name(port_list[index]);
        if (port_name != nullptr) {
            port_names.emplace_back(port_name);
        }
    }
    sp_free_port_list(port_list);
    return port_names;
}
} // namespace pendulum::gui

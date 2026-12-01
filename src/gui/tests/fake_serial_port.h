#pragma once
#include <algorithm>
#include <deque>
#include <string>
#include <string_view>
#include <vector>

#include "core/serial_port.h"

namespace pendulum::gui::testing {
// Scripted serial port: tests queue incoming bytes and inspect what was written.
class FakeSerialPort final : public ISerialPort {
  public:
    bool open(const std::string& device_path) override {
        if (should_fail_open) {
            return false;
        }
        opened_path = device_path;
        is_open_ = true;
        return true;
    }

    void close() override { is_open_ = false; }
    bool is_open() const override { return is_open_; }

    std::optional<std::size_t> read_some(std::span<char> buffer, double) override {
        if (should_fail_read) {
            return std::nullopt;
        }
        std::size_t byte_count{0};
        while (byte_count < buffer.size() && !incoming_bytes_.empty()) {
            buffer[byte_count++] = incoming_bytes_.front();
            incoming_bytes_.pop_front();
        }
        return byte_count;
    }

    bool write_all(std::string_view bytes) override {
        if (should_fail_write) {
            return false;
        }
        written_lines.emplace_back(bytes);
        return true;
    }

    void queue_incoming(std::string_view bytes) {
        incoming_bytes_.insert(incoming_bytes_.end(), bytes.begin(), bytes.end());
    }

    [[nodiscard]] std::size_t count_written(std::string_view line) const {
        return static_cast<std::size_t>(std::ranges::count(written_lines, std::string{line}));
    }

    std::vector<std::string> written_lines;
    std::string opened_path;
    bool should_fail_open{false};
    bool should_fail_read{false};
    bool should_fail_write{false};

  private:
    std::deque<char> incoming_bytes_;
    bool is_open_{false};
};
} // namespace pendulum::gui::testing

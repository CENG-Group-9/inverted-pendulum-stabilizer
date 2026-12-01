#include "core/line_splitter.h"

#include <utility>

namespace pendulum::gui {
std::vector<std::string> LineSplitter::feed(std::string_view chunk) {
    pending_bytes_.append(chunk);

    std::vector<std::string> lines;
    std::size_t line_start{0};
    while (true) {
        const std::size_t newline_position = pending_bytes_.find('\n', line_start);
        if (newline_position == std::string::npos) {
            break;
        }
        std::string line = pending_bytes_.substr(line_start, newline_position - line_start);
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (!line.empty()) {
            lines.push_back(std::move(line));
        }
        line_start = newline_position + 1;
    }
    pending_bytes_.erase(0, line_start);

    if (pending_bytes_.size() > kMaximumPendingBytes) {
        pending_bytes_.clear(); // resync after a garbage burst
    }
    return lines;
}
} // namespace pendulum::gui

#pragma once
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace pendulum::gui {
// Turns raw serial byte chunks into complete lines; empty lines are skipped.
class LineSplitter {
  public:
    // Pending bytes beyond this without a newline are dropped to resync after garbage.
    static constexpr std::size_t kMaximumPendingBytes = 512;

    // Returns the lines completed by this chunk, without "\n" or a trailing "\r".
    [[nodiscard]] std::vector<std::string> feed(std::string_view chunk);

    [[nodiscard]] std::size_t pending_byte_count() const { return pending_bytes_.size(); }
    void clear() { pending_bytes_.clear(); }

  private:
    std::string pending_bytes_;
};
} // namespace pendulum::gui

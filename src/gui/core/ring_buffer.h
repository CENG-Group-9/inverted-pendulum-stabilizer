#pragma once
#include <cstddef>
#include <vector>

namespace pendulum::gui {
// Fixed-capacity history; pushing into a full buffer overwrites the oldest item.
template <typename Item> class RingBuffer {
  public:
    explicit RingBuffer(std::size_t capacity) : items_(capacity) {}

    void push(const Item& item) {
        if (items_.empty()) {
            return;
        }
        items_[(oldest_index_ + size_) % items_.size()] = item;
        if (size_ < items_.size()) {
            ++size_;
        } else {
            oldest_index_ = (oldest_index_ + 1) % items_.size();
        }
    }

    void clear() {
        oldest_index_ = 0;
        size_ = 0;
    }

    [[nodiscard]] std::size_t size() const { return size_; }
    [[nodiscard]] std::size_t capacity() const { return items_.size(); }
    [[nodiscard]] bool is_empty() const { return size_ == 0; }

    // Index 0 is the oldest item; the caller keeps index below size().
    [[nodiscard]] const Item& at(std::size_t index) const {
        return items_[(oldest_index_ + index) % items_.size()];
    }

    // Oldest first, for plotting.
    [[nodiscard]] std::vector<Item> to_vector() const {
        std::vector<Item> ordered;
        ordered.reserve(size_);
        for (std::size_t index = 0; index < size_; ++index) {
            ordered.push_back(at(index));
        }
        return ordered;
    }

  private:
    std::vector<Item> items_;
    std::size_t oldest_index_{0};
    std::size_t size_{0};
};
} // namespace pendulum::gui

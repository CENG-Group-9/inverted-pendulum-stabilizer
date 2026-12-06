#include "state_stream.h"

namespace pendulum::firmware {

StateStream::~StateStream() {
    for (std::size_t index{0}; index < subscriber_count_; ++index) {
        vQueueDelete(queues_[index]);
    }
}

QueueHandle_t StateStream::subscribe(UBaseType_t length) {
    if (subscriber_count_ == kMaxSubscribers || length == 0) {
        return nullptr;
    }
    const QueueHandle_t queue{xQueueCreate(length, sizeof(StateSample))};
    if (queue == nullptr) {
        return nullptr;
    }
    queues_[subscriber_count_] = queue;
    is_mailbox_[subscriber_count_] = length == 1;
    ++subscriber_count_;
    return queue;
}

void StateStream::publish(const StateSample& sample) {
    for (std::size_t index{0}; index < subscriber_count_; ++index) {
        const QueueHandle_t queue{queues_[index]};
        if (is_mailbox_[index]) {
            static_cast<void>(xQueueOverwrite(queue, &sample));
            continue;
        }
        if (xQueueSend(queue, &sample, 0) != pdTRUE) {
            // Dolu kuyrukta en eski örnek atılır; en yeni örnek her zaman yer bulur
            StateSample dropped{};
            static_cast<void>(xQueueReceive(queue, &dropped, 0));
            static_cast<void>(xQueueSend(queue, &sample, 0));
        }
    }
}

} // namespace pendulum::firmware

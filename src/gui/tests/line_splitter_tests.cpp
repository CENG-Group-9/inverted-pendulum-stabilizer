#include <string>
#include <vector>

#include "core/line_splitter.h"
#include "core/ring_buffer.h"
#include "test_support.h"

using namespace pendulum::gui;

namespace {
void test_whole_lines_in_one_chunk() {
    LineSplitter splitter;
    const std::vector<std::string> lines = splitter.feed("a,1\nb,2\r\nc,3\n");
    PENDULUM_CHECK(lines.size() == 3);
    PENDULUM_CHECK(lines[0] == "a,1");
    PENDULUM_CHECK(lines[1] == "b,2"); // "\r" dropped
    PENDULUM_CHECK(lines[2] == "c,3");
    PENDULUM_CHECK(splitter.pending_byte_count() == 0);
}

void test_line_across_chunk_boundaries() {
    LineSplitter splitter;
    PENDULUM_CHECK(splitter.feed("1.0,2").empty());
    PENDULUM_CHECK(splitter.feed(".0,3.0,").empty());
    const std::vector<std::string> lines = splitter.feed("4.0\r");
    PENDULUM_CHECK(lines.empty()); // "\r" arrived, "\n" has not
    const std::vector<std::string> completed = splitter.feed("\nnext");
    PENDULUM_CHECK(completed.size() == 1);
    PENDULUM_CHECK(completed[0] == "1.0,2.0,3.0,4.0");
    PENDULUM_CHECK(splitter.pending_byte_count() == 4);
}

void test_empty_lines_are_skipped() {
    LineSplitter splitter;
    const std::vector<std::string> lines = splitter.feed("\n\r\nx\n");
    PENDULUM_CHECK(lines.size() == 1);
    PENDULUM_CHECK(lines[0] == "x");
}

void test_garbage_resync() {
    LineSplitter splitter;
    const std::string garbage(LineSplitter::kMaximumPendingBytes + 1, 'z');
    PENDULUM_CHECK(splitter.feed(garbage).empty());
    PENDULUM_CHECK(splitter.pending_byte_count() == 0);
    const std::vector<std::string> lines = splitter.feed("ok\n");
    PENDULUM_CHECK(lines.size() == 1);
    PENDULUM_CHECK(lines[0] == "ok");
}

void test_ring_buffer_overwrites_oldest() {
    RingBuffer<int> buffer{3};
    PENDULUM_CHECK(buffer.is_empty());
    buffer.push(1);
    buffer.push(2);
    PENDULUM_CHECK(buffer.size() == 2);
    buffer.push(3);
    buffer.push(4);
    PENDULUM_CHECK(buffer.size() == 3);
    PENDULUM_CHECK(buffer.capacity() == 3);
    PENDULUM_CHECK((buffer.to_vector() == std::vector<int>{2, 3, 4}));
    PENDULUM_CHECK(buffer.at(0) == 2);
    buffer.clear();
    PENDULUM_CHECK(buffer.is_empty());
    buffer.push(9);
    PENDULUM_CHECK((buffer.to_vector() == std::vector<int>{9}));
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("whole lines in one chunk", test_whole_lines_in_one_chunk);
    run_test("line across chunk boundaries", test_line_across_chunk_boundaries);
    run_test("empty lines are skipped", test_empty_lines_are_skipped);
    run_test("garbage resync", test_garbage_resync);
    run_test("ring buffer overwrites oldest", test_ring_buffer_overwrites_oldest);
    return pendulum::gui::testing::finish_tests();
}

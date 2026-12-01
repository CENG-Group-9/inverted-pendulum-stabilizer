#pragma once
#include <cmath>
#include <iostream>

namespace pendulum::gui::testing {
// Tiny assertion helper: no test framework is installed on the team machines.
inline int& failure_count() {
    static int count{0};
    return count;
}

inline int& check_count() {
    static int count{0};
    return count;
}

inline void report_check(bool is_passing, const char* expression, const char* file_name,
                         int line_number) {
    ++check_count();
    if (!is_passing) {
        ++failure_count();
        std::cerr << file_name << ":" << line_number << ": check failed: " << expression << "\n";
    }
}

inline void run_test(const char* test_name, void (*test_function)()) {
    std::cout << "[ run ] " << test_name << "\n";
    test_function();
}

// Prints the summary and returns the process exit code.
inline int finish_tests() {
    std::cout << check_count() << " checks, " << failure_count() << " failed\n";
    return failure_count() == 0 ? 0 : 1;
}
} // namespace pendulum::gui::testing

#define PENDULUM_CHECK(condition)                                                                  \
    ::pendulum::gui::testing::report_check((condition), #condition, __FILE__, __LINE__)

#define PENDULUM_CHECK_NEAR(actual, expected, tolerance)                                           \
    ::pendulum::gui::testing::report_check(std::abs((actual) - (expected)) <= (tolerance),         \
                                           #actual " ~ " #expected, __FILE__, __LINE__)

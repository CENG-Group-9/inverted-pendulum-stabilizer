#include "core/device_line.h"

#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <system_error>
#include <vector>

namespace pendulum::gui {
namespace {
constexpr std::size_t kTelemetryFieldCount = 4;
constexpr std::size_t kAckMinimumFieldCount = 3;
constexpr std::size_t kAckReasonFieldIndex = 3;
constexpr std::size_t kTaggedPairFieldCount = 2;
constexpr std::size_t kSecondFieldIndex = 1;
constexpr std::size_t kAckStatusFieldIndex = 2;

bool is_space(char character) {
    return character == ' ' || character == '\t' || character == '\r' || character == '\n';
}

std::string_view trim(std::string_view text) {
    while (!text.empty() && is_space(text.front())) {
        text.remove_prefix(1);
    }
    while (!text.empty() && is_space(text.back())) {
        text.remove_suffix(1);
    }
    return text;
}

bool starts_with_letter(std::string_view text) {
    return !text.empty() && std::isalpha(static_cast<unsigned char>(text.front())) != 0;
}

std::vector<std::string_view> split_fields(std::string_view text) {
    std::vector<std::string_view> fields;
    std::size_t cursor{0};
    while (true) {
        const std::size_t comma_position = text.find(',', cursor);
        if (comma_position == std::string_view::npos) {
            fields.push_back(text.substr(cursor));
            return fields;
        }
        fields.push_back(text.substr(cursor, comma_position - cursor));
        cursor = comma_position + 1;
    }
}

// Accepts a leading '+' like the mobile app's parser; rejects NaN and infinity.
std::optional<double> parse_finite_number(std::string_view field) {
    field = trim(field);
    if (field.size() > 1 && field.front() == '+' && field[1] != '-') {
        field.remove_prefix(1);
    }
    double value{0.0};
    const auto [parse_end, parse_error] =
        std::from_chars(field.data(), field.data() + field.size(), value);
    if (parse_error != std::errc{} || parse_end != field.data() + field.size() ||
        !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

std::optional<int> parse_id(std::string_view field) {
    field = trim(field);
    if (field.size() > 1 && field.front() == '+' && field[1] != '-') {
        field.remove_prefix(1); // like Dart int.tryParse
    }
    int value{0};
    const auto [parse_end, parse_error] =
        std::from_chars(field.data(), field.data() + field.size(), value);
    if (parse_error != std::errc{} || parse_end != field.data() + field.size()) {
        return std::nullopt;
    }
    return value;
}

std::optional<DeviceLine> parse_telemetry(std::string_view text) {
    const std::vector<std::string_view> fields = split_fields(text);
    if (fields.size() != kTelemetryFieldCount) {
        return std::nullopt;
    }
    std::array<double, kTelemetryFieldCount> values{};
    for (std::size_t field_index = 0; field_index < kTelemetryFieldCount; ++field_index) {
        const std::optional<double> value = parse_finite_number(fields[field_index]);
        if (!value) {
            return std::nullopt;
        }
        values[field_index] = *value;
    }
    Telemetry telemetry{};
    telemetry.cart_position_meters = values[0];
    telemetry.cart_velocity_meters_per_second = values[1];
    telemetry.rod_angle_radians = wrap_radians(values[2]);
    telemetry.rod_angular_velocity_radians_per_second = values[3];
    return telemetry;
}

// `ack,<id>,1` or `ack,<id>,0,<reason>`; the reason may contain commas.
std::optional<DeviceLine> parse_ack(std::string_view text,
                                    const std::vector<std::string_view>& fields) {
    if (fields.size() < kAckMinimumFieldCount) {
        return std::nullopt;
    }
    const std::optional<int> id = parse_id(fields[kSecondFieldIndex]);
    const std::string_view status = trim(fields[kAckStatusFieldIndex]);
    if (!id || (status != "1" && status != "0")) {
        return std::nullopt;
    }
    Ack ack{};
    ack.id = *id;
    ack.is_accepted = status == "1";
    if (fields.size() > kAckReasonFieldIndex) {
        const std::size_t reason_start =
            static_cast<std::size_t>(fields[kAckReasonFieldIndex].data() - text.data());
        ack.reason = std::string{trim(text.substr(reason_start))};
    }
    return ack;
}
} // namespace

std::optional<DeviceLine> parse_device_line(std::string_view line) {
    const std::string_view text = trim(line);
    if (text.empty()) {
        return std::nullopt;
    }
    if (!starts_with_letter(text)) {
        return parse_telemetry(text);
    }

    const std::vector<std::string_view> fields = split_fields(text);
    if (fields[0] == "ack") {
        return parse_ack(text, fields);
    }
    if (fields[0] == "mode" && fields.size() == kTaggedPairFieldCount) {
        const std::optional<PendulumMode> mode =
            mode_from_wire_name(trim(fields[kSecondFieldIndex]));
        if (mode) {
            return ModeLine{*mode};
        }
        return std::nullopt;
    }
    if (fields[0] == "fault" && fields.size() == kTaggedPairFieldCount) {
        const std::string_view name = trim(fields[kSecondFieldIndex]);
        if (!name.empty()) {
            return FaultLine{std::string{name}};
        }
    }
    return std::nullopt;
}
} // namespace pendulum::gui

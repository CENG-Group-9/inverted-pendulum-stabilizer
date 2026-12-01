#include "core/simulated_serial_port.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <utility>

#include "core/command_parser.h"
#include "core/lqr_design.h"
#include "core/simulation_constants.h"

namespace pendulum::gui {
namespace {
constexpr std::size_t kValueBufferSize = 64;
// Absorbs floating point error when counting whole ticks.
constexpr double kTickToleranceSeconds = 1e-9;

// Four decimals like the command encoder; a negative zero result becomes "0.0000".
std::string format_value(double value) {
    std::array<char, kValueBufferSize> buffer{};
    std::snprintf(buffer.data(), buffer.size(), "%.4f", value);
    std::string text{buffer.data()};
    return text == "-0.0000" ? std::string{"0.0000"} : text;
}

std::string format_telemetry_line(const Telemetry& telemetry) {
    return format_value(telemetry.cart_position_meters) + ',' +
           format_value(telemetry.cart_velocity_meters_per_second) + ',' +
           format_value(telemetry.rod_angle_radians) + ',' +
           format_value(telemetry.rod_angular_velocity_radians_per_second) + '\n';
}

std::string format_ack_line(const Ack& ack) {
    std::string line = "ack," + std::to_string(ack.id) + (ack.is_accepted ? ",1" : ",0");
    if (!ack.is_accepted && !ack.reason.empty()) {
        line += ',' + ack.reason;
    }
    return line + '\n';
}
} // namespace

SimulatedSerialPort::SimulatedSerialPort(Clock clock) : clock_{std::move(clock)} {}

bool SimulatedSerialPort::open(const std::string& device_path) {
    if (device_path != kSimulationPortName || !clock_) {
        return false;
    }
    // Solve the controller design now so the first stabilize command does not stall a frame.
    [[maybe_unused]] const ControllerDesign& design = controller_design();
    simulator_ = CartPoleSimulator{};
    incoming_lines_.clear();
    outgoing_bytes_.clear();
    last_reported_mode_.reset();
    last_reported_fault_.reset();
    last_tick_seconds_ = clock_();
    is_open_ = true;
    queue_mode_and_fault_changes();
    return true;
}

void SimulatedSerialPort::close() {
    is_open_ = false;
    outgoing_bytes_.clear();
}

std::optional<std::size_t> SimulatedSerialPort::read_some(std::span<char> buffer, double) {
    if (!is_open_) {
        return std::nullopt;
    }
    advance_to_now();
    const std::size_t byte_count = std::min(buffer.size(), outgoing_bytes_.size());
    std::copy_n(outgoing_bytes_.begin(), byte_count, buffer.begin());
    outgoing_bytes_.erase(0, byte_count);
    return byte_count;
}

bool SimulatedSerialPort::write_all(std::string_view bytes) {
    if (!is_open_) {
        return false;
    }
    advance_to_now();
    for (const std::string& line : incoming_lines_.feed(bytes)) {
        handle_line(line);
    }
    return true;
}

// Runs whole 20 ms ticks up to the clock; time older than the catch-up limit is dropped.
void SimulatedSerialPort::advance_to_now() {
    const double now_seconds = clock_();
    last_tick_seconds_ = std::max(last_tick_seconds_, now_seconds - kMaximumCatchUpSeconds);
    while (now_seconds - last_tick_seconds_ >= kTelemetryPeriodSeconds - kTickToleranceSeconds) {
        last_tick_seconds_ += kTelemetryPeriodSeconds;
        simulator_.advance(kTelemetryPeriodSeconds);
        queue_tick_output();
    }
}

void SimulatedSerialPort::queue_tick_output() {
    queue_mode_and_fault_changes();
    outgoing_bytes_ += format_telemetry_line(simulator_.telemetry());
}

void SimulatedSerialPort::queue_mode_and_fault_changes() {
    if (last_reported_mode_ != simulator_.mode()) {
        last_reported_mode_ = simulator_.mode();
        outgoing_bytes_ += "mode,";
        outgoing_bytes_ += wire_name(simulator_.mode());
        outgoing_bytes_ += '\n';
    }
    if (last_reported_fault_ != simulator_.fault()) {
        last_reported_fault_ = simulator_.fault();
        if (last_reported_fault_) {
            outgoing_bytes_ += "fault," + *last_reported_fault_ + '\n';
        }
    }
}

// Heartbeats and acks follow the device: malformed lines get no answer at all.
void SimulatedSerialPort::handle_line(const std::string& line) {
    if (is_heartbeat_line(line)) {
        simulator_.notify_heartbeat();
        return;
    }
    const std::optional<Command> command = parse_command_line(line);
    if (!command) {
        return;
    }
    outgoing_bytes_ += format_ack_line(simulator_.handle_command(*command));
    queue_mode_and_fault_changes();
}
} // namespace pendulum::gui

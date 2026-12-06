#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <imgui.h>
#include <libserialport.h>

#include "command_session.h"
#include "protocol.h"

namespace pendulum::gui {
inline constexpr std::string_view kDefaultSerialDevicePath = "/dev/ttyUSB0";
inline constexpr int kDefaultSerialBaudRate = 115200;

// A sample older than this means the device is unknown (same rule as the mobile app).
inline constexpr std::chrono::milliseconds kTelemetryStaleAfter{500};

// Reads newline-terminated CSV telemetry from a USB serial port on its own thread.
class SerialTelemetrySource {
  public:
    SerialTelemetrySource(std::string device_path, int baud_rate)
        : device_path_{std::move(device_path)}, baud_rate_{baud_rate} {
        start_reader();
    }

    // Stops the reader, then restarts it on the new settings.
    void reconnect(std::string device_path, int baud_rate) {
        stop_reader();
        {
            const std::scoped_lock lock{telemetry_mutex_};
            latest_telemetry_.reset(); // samples from the old port are not valid here
        }
        device_path_ = std::move(device_path);
        baud_rate_ = baud_rate;
        start_reader();
    }

    [[nodiscard]] const std::string& device_path() const { return device_path_; }
    [[nodiscard]] int baud_rate() const { return baud_rate_; }

    // The latest sample, or nullopt when the port is closed or the sample is stale.
    [[nodiscard]] std::optional<SystemStatus> latest_telemetry() const {
        if (!is_connected_.load()) {
            return std::nullopt; // a stale sample must not outlive the connection
        }
        const std::scoped_lock lock{telemetry_mutex_};
        if (std::chrono::steady_clock::now() - latest_arrival_ > kTelemetryStaleAfter) {
            return std::nullopt;
        }
        return latest_telemetry_;
    }

    [[nodiscard]] bool is_connected() const { return is_connected_.load(); }

    // Queues a command for the reader thread, which owns the port. Commands are written
    // in order; the oldest is dropped if the queue is full.
    void send_command(std::string command) {
        const std::scoped_lock lock{command_mutex_};
        if (pending_commands_.size() >= kMaximumPendingCommands) {
            pending_commands_.pop_front();
        }
        pending_commands_.push_back(std::move(command));
    }

  private:
    static constexpr unsigned int kReadTimeoutMilliseconds = 100;
    static constexpr unsigned int kWriteTimeoutMilliseconds = 100;
    static constexpr std::size_t kMaximumPendingBytes = 512;
    static constexpr std::size_t kMaximumPendingCommands = 16;
    static constexpr std::chrono::seconds kReconnectDelay{1};
    static constexpr std::chrono::milliseconds kReconnectSlice{50};

    void start_reader() {
        reader_ = std::jthread{[this](std::stop_token stop_token) { run(stop_token); }};
    }

    void stop_reader() {
        reader_.request_stop();
        if (reader_.joinable()) {
            reader_.join();
        }
    }

    // Waits between reconnects in slices so a stop request is not delayed.
    [[nodiscard]] static bool wait_before_reconnect(std::stop_token stop_token) {
        for (std::chrono::milliseconds waited{}; waited < kReconnectDelay;
             waited += kReconnectSlice) {
            if (stop_token.stop_requested()) {
                return false;
            }
            std::this_thread::sleep_for(kReconnectSlice);
        }
        return !stop_token.stop_requested();
    }

    // Returns an open port the caller owns, or nullptr when it cannot be opened.
    [[nodiscard]] sp_port* open_port() const {
        sp_port* serial_port = nullptr;
        if (sp_get_port_by_name(device_path_.c_str(), &serial_port) != SP_OK) {
            return nullptr;
        }
        if (sp_open(serial_port, SP_MODE_READ_WRITE) != SP_OK ||
            sp_set_baudrate(serial_port, baud_rate_) != SP_OK) {
            sp_close(serial_port);
            sp_free_port(serial_port);
            return nullptr;
        }
        return serial_port;
    }

    void run(std::stop_token stop_token) {
        while (!stop_token.stop_requested()) {
            if (sp_port* serial_port = open_port()) {
                is_connected_.store(true);
                read_until_disconnected(serial_port, stop_token);
                is_connected_.store(false);
                sp_close(serial_port);
                sp_free_port(serial_port);
                continue;
            }
            if (!wait_before_reconnect(stop_token)) {
                return;
            }
        }
    }

    void read_until_disconnected(sp_port* serial_port, std::stop_token stop_token) {
        std::string pending_bytes;
        std::array<char, 256> chunk{};

        while (!stop_token.stop_requested()) {
            if (!write_pending_commands(serial_port)) {
                return; // the port is no longer writable
            }
            const int byte_count =
                sp_blocking_read(serial_port, chunk.data(), chunk.size(), kReadTimeoutMilliseconds);
            if (byte_count < 0) {
                return; // port error or cable unplugged
            }
            if (byte_count == 0) {
                continue; // read timeout
            }
            pending_bytes.append(chunk.data(), static_cast<std::size_t>(byte_count));
            consume_complete_lines(pending_bytes);
        }
    }

    // Writes from the reader thread so the port never has two owners.
    // Returns false when the port can no longer take a command.
    [[nodiscard]] bool write_pending_commands(sp_port* serial_port) {
        std::deque<std::string> commands;
        {
            const std::scoped_lock lock{command_mutex_};
            commands.swap(pending_commands_);
        }
        for (const std::string& command : commands) {
            if (!write_command(serial_port, command)) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] static bool write_command(sp_port* serial_port, std::string_view command) {

        std::size_t written_bytes = 0;
        while (written_bytes < command.size()) {
            const sp_return written =
                sp_blocking_write(serial_port, command.data() + written_bytes,
                                  command.size() - written_bytes, kWriteTimeoutMilliseconds);
            if (written <= 0) {
                return false;
            }
            written_bytes += static_cast<std::size_t>(written);
        }
        return true;
    }

    void consume_complete_lines(std::string& pending_bytes) {
        while (true) {
            const std::size_t newline_position = pending_bytes.find('\n');
            if (newline_position == std::string::npos) {
                break;
            }

            std::string_view line{pending_bytes.data(), newline_position};
            if (!line.empty() && line.back() == '\r') {
                line.remove_suffix(1); // tolerate "\r\n" line endings
            }
            if (const auto status = parse_telemetry_line(line)) {
                publish(*status);
            }
            pending_bytes.erase(0, newline_position + 1);
        }

        if (pending_bytes.size() > kMaximumPendingBytes) {
            pending_bytes.clear(); // resync after a garbage burst
        }
    }

    void publish(SystemStatus status) {
        // The device sends no timestamp, so stamp the arrival time here.
        const auto now = std::chrono::steady_clock::now();
        status.time_seconds = std::chrono::duration<double>(now - start_time_).count();
        const std::scoped_lock lock{telemetry_mutex_};
        latest_telemetry_ = status;
        latest_arrival_ = now;
    }

    std::string device_path_;
    int baud_rate_{kDefaultSerialBaudRate};
    mutable std::mutex telemetry_mutex_;
    std::mutex command_mutex_;
    std::deque<std::string> pending_commands_;
    std::optional<SystemStatus> latest_telemetry_;
    std::chrono::steady_clock::time_point latest_arrival_{};
    std::atomic<bool> is_connected_{false};
    std::chrono::steady_clock::time_point start_time_{std::chrono::steady_clock::now()};
    std::jthread reader_; // declared last: joins before the members above are destroyed
};

class StatusController {
  public:
    explicit StatusController(
        std::string serial_device_path = std::string{kDefaultSerialDevicePath},
        int baud_rate = kDefaultSerialBaudRate)
        : telemetry_source_{std::move(serial_device_path), baud_rate},
          command_session_{[this](std::string_view line) { send_control_command(line); }},
          demo_start_time_{std::chrono::steady_clock::now()} {
        current_status_ = get_demo_sensor_readings();
    }

    void update_status() {
        live_telemetry_ = telemetry_source_.latest_telemetry();
        command_session_.update(live_telemetry_, std::chrono::steady_clock::now());

        // Demo data only when asked for or when no port is open. An open port without fresh
        // telemetry freezes the last sample, so a dead link never looks like a moving rig.
        is_using_demo_data_ =
            is_demo_data_enabled_ || (!live_telemetry_ && !telemetry_source_.is_connected());
        if (is_using_demo_data_) {
            current_status_ = get_demo_sensor_readings();
        } else if (live_telemetry_) {
            current_status_ = *live_telemetry_;
        }
    }

    // Commands are sent at once and confirmed from telemetry; see CommandSession.
    void request_start() { command_session_.request_start(std::chrono::steady_clock::now()); }
    void request_controller(ControllerMode mode) {
        command_session_.request_controller(mode, std::chrono::steady_clock::now());
    }
    void request_reset() { command_session_.request_reset(std::chrono::steady_clock::now()); }

    [[nodiscard]] const CommandSession& command_session() const { return command_session_; }
    // The latest fresh sample from the device, or nullopt when there is none.
    [[nodiscard]] const std::optional<SystemStatus>& live_telemetry() const {
        return live_telemetry_;
    }

    // Applies new settings by restarting the reader thread.
    void set_serial_connection(std::string device_path, int baud_rate) {
        telemetry_source_.reconnect(std::move(device_path), baud_rate);
    }

    void set_demo_data_enabled(bool is_enabled) { is_demo_data_enabled_ = is_enabled; }

    [[nodiscard]] bool is_demo_data_enabled() const { return is_demo_data_enabled_; }
    // True when the frame on screen came from demo data instead of a live sample.
    [[nodiscard]] bool is_using_demo_data() const { return is_using_demo_data_; }
    [[nodiscard]] bool is_telemetry_connected() const { return telemetry_source_.is_connected(); }
    [[nodiscard]] const std::string& serial_device_path() const {
        return telemetry_source_.device_path();
    }
    [[nodiscard]] int serial_baud_rate() const { return telemetry_source_.baud_rate(); }
    [[nodiscard]] const SystemStatus& current_status() const { return current_status_; }

  private:
    // The cart slides back and forth along the rail.
    static constexpr double kCartMaximumOffsetMeters = 0.35;
    static constexpr double kCartMotionPeriodSeconds = 5.2;

    // The rod sways around upright.
    static constexpr double kRodMaximumTiltRadians = 1.0;
    static constexpr double kRodMotionPeriodSeconds = 3.0;
    static constexpr double kRodMotionPhaseOffsetRadians = 2.0;

    static constexpr double kTwoPiRadians = 2.0 * std::numbers::pi;

    SerialTelemetrySource telemetry_source_;
    CommandSession command_session_;
    std::optional<SystemStatus> live_telemetry_;
    bool is_demo_data_enabled_{false};
    bool is_using_demo_data_{true};
    std::chrono::steady_clock::time_point demo_start_time_{};
    SystemStatus current_status_{};

    void send_control_command(std::string_view command) {
        if (!telemetry_source_.is_connected()) {
            return;
        }
        telemetry_source_.send_command(std::string{command});
    }

    [[nodiscard]] SystemStatus get_demo_sensor_readings() const {
        const double elapsed_seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - demo_start_time_)
                .count();

        const double cart_phase_radians =
            kTwoPiRadians * elapsed_seconds / kCartMotionPeriodSeconds;
        const double rod_phase_radians = kTwoPiRadians * elapsed_seconds / kRodMotionPeriodSeconds +
                                         kRodMotionPhaseOffsetRadians;

        const double cart_phase_rate_radians_per_second = kTwoPiRadians / kCartMotionPeriodSeconds;
        const double rod_phase_rate_radians_per_second = kTwoPiRadians / kRodMotionPeriodSeconds;

        SystemStatus status{};
        status.time_seconds = elapsed_seconds;
        status.cart_position_meters = kCartMaximumOffsetMeters * std::sin(cart_phase_radians);
        status.cart_velocity_meters_per_second = kCartMaximumOffsetMeters *
                                                 cart_phase_rate_radians_per_second *
                                                 std::cos(cart_phase_radians);
        status.cart_acceleration_meters_per_second_squared =
            -kCartMaximumOffsetMeters * cart_phase_rate_radians_per_second *
            cart_phase_rate_radians_per_second * std::sin(cart_phase_radians);
        status.rod_angle_radians = kRodMaximumTiltRadians * std::sin(rod_phase_radians);
        status.rod_angular_velocity_radians_per_second = kRodMaximumTiltRadians *
                                                         rod_phase_rate_radians_per_second *
                                                         std::cos(rod_phase_radians);
        return status;
    }
};

// Picks the port and baud rate the telemetry source reads from.
class SerialPortWindow {
  public:
    void show(StatusController& status_controller) {
        if (!is_port_list_loaded_) {
            refresh_port_list();
        }

        if (!ImGui::Begin("Serial Port")) {
            ImGui::End();
            return;
        }

        show_port_combo();
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            refresh_port_list();
        }

        show_baud_rate_combo();
        if (ImGui::Button("Connect")) {
            status_controller.set_serial_connection(selected_port_path_, selected_baud_rate_);
        }
        ImGui::SameLine();
        if (status_controller.live_telemetry()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.2f, 0.8f, 0.2f, 1.0f));
            ImGui::TextUnformatted("(live telemetry)");
            ImGui::PopStyleColor();
        } else if (status_controller.is_telemetry_connected()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.7f, 0.2f, 1.0f));
            ImGui::TextUnformatted("Port open, no valid telemetry");
            ImGui::PopStyleColor();
        } else {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.8f, 0.2f, 0.2f, 1.0f));
            ImGui::TextUnformatted("Disconnected");
            ImGui::PopStyleColor();
        }

        ImGui::Separator();
        bool is_demo_data_enabled = status_controller.is_demo_data_enabled();
        if (ImGui::Checkbox("Use demo data", &is_demo_data_enabled)) {
            status_controller.set_demo_data_enabled(is_demo_data_enabled);
        }
        ImGui::SameLine();
        const char* source_text = "(live telemetry)";
        if (status_controller.is_using_demo_data()) {
            source_text = "(demo data)";
        } else if (!status_controller.live_telemetry()) {
            source_text = "(last sample, frozen)";
        }
        ImGui::TextUnformatted(source_text);
        ImGui::End();
    }

  private:
    static constexpr std::array<int, 7> kBaudRates{9600, 19200, 38400, 57600, 115200, 230400, 921600};

    void refresh_port_list() {
        available_port_paths_.clear();
        sp_port** port_list = nullptr;
        if (sp_list_ports(&port_list) == SP_OK) {
            for (sp_port** port = port_list; *port != nullptr; ++port) {
                available_port_paths_.emplace_back(sp_get_port_name(*port));
            }
            sp_free_port_list(port_list);
        }

        // Keep the current choice when it still exists, otherwise take the first port.
        const bool is_selection_available =
            std::find(available_port_paths_.begin(), available_port_paths_.end(),
                      selected_port_path_) != available_port_paths_.end();
        if (!is_selection_available) {
            selected_port_path_ =
                available_port_paths_.empty() ? std::string{} : available_port_paths_.front();
        }
        is_port_list_loaded_ = true;
    }

    void show_port_combo() {
        const char* preview =
            selected_port_path_.empty() ? "No port found" : selected_port_path_.c_str();
        if (!ImGui::BeginCombo("Port", preview)) {
            return;
        }
        for (const std::string& port_path : available_port_paths_) {
            const bool is_selected = port_path == selected_port_path_;
            if (ImGui::Selectable(port_path.c_str(), is_selected)) {
                selected_port_path_ = port_path;
            }
            if (is_selected) {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }

    void show_baud_rate_combo() {
        const std::string preview = std::to_string(selected_baud_rate_);
        if (!ImGui::BeginCombo("Baud rate", preview.c_str())) {
            return;
        }
        for (const int baud_rate : kBaudRates) {
            const std::string label = std::to_string(baud_rate);
            const bool is_selected = baud_rate == selected_baud_rate_;
            if (ImGui::Selectable(label.c_str(), is_selected)) {
                selected_baud_rate_ = baud_rate;
            }
            if (is_selected) {
                ImGui::SetItemDefaultFocus();
            }
        }
        ImGui::EndCombo();
    }

    std::vector<std::string> available_port_paths_;
    std::string selected_port_path_{kDefaultSerialDevicePath};
    int selected_baud_rate_{kDefaultSerialBaudRate};
    bool is_port_list_loaded_{false};
};
} // namespace pendulum::gui

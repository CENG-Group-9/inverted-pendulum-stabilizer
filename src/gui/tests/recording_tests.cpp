#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>
#include <variant>

#include "core/pendulum_link.h"
#include "core/recording_format.h"
#include "core/recordings_folder.h"
#include "core/session_log.h"
#include "core/session_recorder.h"
#include "core/session_replay.h"
#include "fake_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;
using pendulum::gui::testing::FakeSerialPort;

namespace {
constexpr double kTolerance = 1e-6;
constexpr const char* kTelemetryLine = "0.1,0.0,0.05,0.0\n";

std::filesystem::path test_folder() {
    return std::filesystem::temp_directory_path() / "pendulum_recording_tests";
}

std::string read_file(const std::filesystem::path& file_path) {
    std::ifstream file{file_path, std::ios::binary};
    return std::string{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

std::string valid_header() { return recording_header_text(); }

ReplayLoadResult load_text(SessionReplay& replay, const std::string& text) {
    std::istringstream stream{text};
    return replay.load_from_stream(stream, "memory.csv");
}

// Ten samples one second apart with a mode change at 3 s and a fault at 6 s.
std::string ten_second_recording() {
    std::string text = valid_header();
    for (int second = 0; second < 10; ++second) {
        text += encode_telemetry_row(Telemetry{0.01 * second, 0.0, 0.1 * second, 0.0,
                                               static_cast<double>(second)});
    }
    text += encode_event_row(SessionEvent{0.0, ModeLine{PendulumMode::Idle}});
    text += encode_event_row(SessionEvent{3.0, ModeLine{PendulumMode::SwingUp}});
    text += encode_event_row(SessionEvent{6.0, FaultLine{"motor_stall"}});
    return text;
}

void test_rows_round_trip() {
    const Telemetry telemetry{0.123456789, -0.5, 3.14159265, -2.0, 12.345678};
    const auto telemetry_row = parse_recording_row(encode_telemetry_row(telemetry));
    PENDULUM_CHECK(telemetry_row.has_value());
    const auto* parsed = std::get_if<Telemetry>(&*telemetry_row);
    PENDULUM_CHECK(parsed != nullptr);
    if (parsed != nullptr) {
        PENDULUM_CHECK_NEAR(parsed->cart_position_meters, telemetry.cart_position_meters, kTolerance);
        PENDULUM_CHECK_NEAR(parsed->cart_velocity_meters_per_second, -0.5, kTolerance);
        PENDULUM_CHECK_NEAR(parsed->rod_angle_radians, telemetry.rod_angle_radians, kTolerance);
        PENDULUM_CHECK_NEAR(parsed->rod_angular_velocity_radians_per_second, -2.0, kTolerance);
        PENDULUM_CHECK_NEAR(parsed->time_seconds, 12.345678, kTolerance);
    }

    const SessionEvent target_event{1.5, Command{.id = 7,
                                                  .kind = CommandKind::SetTarget,
                                                  .target_cart_position_meters = -0.25}};
    const SessionEvent drive_event{1.6, Command{.id = 8,
                                                 .kind = CommandKind::Drive,
                                                 .drive_velocity_meters_per_second = 0.1}};
    const SessionEvent controller_event{
        1.7, Command{.id = 9, .kind = CommandKind::SetController, .controller = ControllerKind::Rl}};
    const SessionEvent ack_event{1.8, Ack{9, false, "not available"}};
    for (const SessionEvent& event :
         {target_event, drive_event, controller_event, ack_event,
          SessionEvent{2.0, ModeLine{PendulumMode::Stabilize}},
          SessionEvent{2.1, FaultLine{"motor_stall"}},
          SessionEvent{2.2, Command{.id = 10, .kind = CommandKind::EmergencyStop}}}) {
        const auto row = parse_recording_row(encode_event_row(event));
        PENDULUM_CHECK(row.has_value());
        const auto* parsed_event = row ? std::get_if<SessionEvent>(&*row) : nullptr;
        PENDULUM_CHECK(parsed_event != nullptr);
        if (parsed_event != nullptr) {
            PENDULUM_CHECK_NEAR(parsed_event->time_seconds, event.time_seconds, kTolerance);
            PENDULUM_CHECK(parsed_event->payload.index() == event.payload.index());
        }
    }
    const auto controller_row = parse_recording_row(encode_event_row(controller_event));
    const auto* controller_command =
        std::get_if<Command>(&std::get<SessionEvent>(*controller_row).payload);
    PENDULUM_CHECK(controller_command != nullptr && controller_command->controller == ControllerKind::Rl);
    const auto ack_row = parse_recording_row(encode_event_row(ack_event));
    const auto* parsed_ack = std::get_if<Ack>(&std::get<SessionEvent>(*ack_row).payload);
    PENDULUM_CHECK(parsed_ack != nullptr && !parsed_ack->is_accepted && parsed_ack->reason == "not available");

    // Text with separators cannot break the row.
    const auto fault_row =
        parse_recording_row(encode_event_row(SessionEvent{0.0, FaultLine{"a,b\n#c"}}));
    PENDULUM_CHECK(fault_row.has_value());
}

void test_bad_rows_are_rejected() {
    PENDULUM_CHECK(!parse_recording_row("").has_value());
    PENDULUM_CHECK(parse_recording_row("telemetry,1.0,0,0,0,0,,,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("telemetry,1.0,0,0,0,,,,,").has_value()); // empty value
    PENDULUM_CHECK(!parse_recording_row("telemetry,abc,0,0,0,0,,,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("telemetry,1.0,0,0,nan,0,,,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("telemetry,1.0,0,0,0,0").has_value()); // too few cells
    PENDULUM_CHECK(!parse_recording_row("mode,1.0,,,,,,flying,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("ack,1.0,,,,,x,accepted,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("ack,1.0,,,,,3,maybe,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("command,1.0,,,,,3,teleport,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("command,1.0,,,,,3,set_target,,").has_value());
    PENDULUM_CHECK(!parse_recording_row("command,1.0,,,,,3,set_controller,,gpt").has_value());
    PENDULUM_CHECK(!parse_recording_row("note,1.0,,,,,,,,").has_value());
    PENDULUM_CHECK(parse_recording_row("telemetry,1.0,0,0,0,0,,,,\r").has_value()); // Excel line end
}

void test_malformed_files_are_handled() {
    SessionReplay replay;
    PENDULUM_CHECK(!load_text(replay, "").is_loaded);
    PENDULUM_CHECK(!load_text(replay, "a,b,c\n1,2,3\n").is_loaded);
    const ReplayLoadResult future =
        load_text(replay, "#pendulum_recording,version=2\n" + valid_header().substr(valid_header().find('\n') + 1));
    PENDULUM_CHECK(!future.is_loaded && future.error.find("version") != std::string::npos);
    PENDULUM_CHECK(!load_text(replay, "#pendulum_recording,version=1\nkind,time\n").is_loaded);
    PENDULUM_CHECK(!load_text(replay, valid_header()).is_loaded); // no telemetry
    PENDULUM_CHECK(!replay.is_loaded());
    PENDULUM_CHECK(!replay.load(test_folder() / "missing.csv").is_loaded);

    // Bad rows are skipped and counted, good ones kept; CRLF files load.
    std::string text = valid_header();
    text += "telemetry,0.0,0.1,0,0,0,,,,\r\n";
    text += "telemetry,garbage\n";
    text += "\n";
    text += "mode,1.0,,,,,,warp,,\n";
    text += "telemetry,1.0,0.2,0,0,0,,,,\n";
    const ReplayLoadResult result = load_text(replay, text);
    PENDULUM_CHECK(result.is_loaded);
    PENDULUM_CHECK(result.skipped_row_count == 2);
    PENDULUM_CHECK(replay.data().samples.size() == 2);
    PENDULUM_CHECK(replay.skipped_row_count() == 2);

    // A refused file leaves the loaded replay as it was.
    PENDULUM_CHECK(!load_text(replay, "nonsense").is_loaded);
    PENDULUM_CHECK(replay.is_loaded() && replay.data().samples.size() == 2);
}

void test_seek_and_playback() {
    SessionReplay replay;
    PENDULUM_CHECK(load_text(replay, ten_second_recording()).is_loaded);
    PENDULUM_CHECK_NEAR(replay.begin_seconds(), 0.0, kTolerance);
    PENDULUM_CHECK_NEAR(replay.end_seconds(), 9.0, kTolerance);
    PENDULUM_CHECK(replay.latest_sample().has_value());
    PENDULUM_CHECK(replay.history().size() == 1);
    PENDULUM_CHECK(replay.mode() == PendulumMode::Idle);

    replay.seek(4.5);
    PENDULUM_CHECK_NEAR(replay.latest_sample()->time_seconds, 4.0, kTolerance);
    PENDULUM_CHECK(replay.history().size() == 5);
    PENDULUM_CHECK(replay.mode() == PendulumMode::SwingUp);
    PENDULUM_CHECK(!replay.last_fault().has_value());

    replay.seek(6.0); // an event exactly at the position counts
    PENDULUM_CHECK(replay.last_fault() == "motor_stall");
    PENDULUM_CHECK_NEAR(replay.latest_sample()->rod_angle_radians, 0.6, kTolerance);

    replay.seek(2.0); // rewinding drops the later samples and events
    PENDULUM_CHECK(replay.history().size() == 3);
    PENDULUM_CHECK_NEAR(replay.history().at(2).time_seconds, 2.0, kTolerance);
    PENDULUM_CHECK(replay.mode() == PendulumMode::Idle);
    PENDULUM_CHECK(!replay.last_fault().has_value());

    replay.seek(-5.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 0.0, kTolerance);
    replay.seek(99.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 9.0, kTolerance);
    PENDULUM_CHECK(replay.history().size() == 10);

    // Playback follows the speed, is clamped to the allowed range and stops at the end.
    replay.seek(0.0);
    replay.advance(1.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 0.0, kTolerance); // not playing
    replay.play();
    replay.advance(1.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 1.0, kTolerance);
    replay.set_speed(2.0);
    replay.advance(1.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 3.0, kTolerance);
    replay.set_speed(0.5);
    replay.advance(2.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 4.0, kTolerance);
    replay.set_speed(100.0);
    PENDULUM_CHECK_NEAR(replay.speed(), SessionReplay::kMaximumSpeed, kTolerance);
    replay.advance(10.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 9.0, kTolerance);
    PENDULUM_CHECK(!replay.is_playing());
    replay.play(); // from the end it starts over
    PENDULUM_CHECK(replay.is_playing());
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 0.0, kTolerance);
    replay.pause();
    replay.advance(1.0);
    PENDULUM_CHECK_NEAR(replay.position_seconds(), 0.0, kTolerance);

    replay.clear();
    PENDULUM_CHECK(!replay.is_loaded());
    PENDULUM_CHECK(!replay.latest_sample().has_value());
}

void test_recorder_round_trip_through_a_link() {
    std::filesystem::remove_all(test_folder());
    const std::filesystem::path file_path = test_folder() / "nested" / "round_trip.csv";

    auto fake_port = std::make_unique<FakeSerialPort>();
    FakeSerialPort* port = fake_port.get();
    PendulumLink link{std::move(fake_port)};
    SessionLog log;
    SessionRecorder recorder;
    link.add_observer(&log);
    link.add_observer(&recorder);

    PENDULUM_CHECK(link.connect("COM_TEST"));
    port->queue_incoming("0.1,0.0,0.05,0.0\nmode,idle\n");
    link.poll(100.0);
    RecordingStartState start_state;
    start_state.mode = link.mode();
    PENDULUM_CHECK(recorder.start(file_path, 100.0, start_state));
    PENDULUM_CHECK(recorder.is_recording());
    PENDULUM_CHECK(recorder.file_name() == "round_trip.csv");

    port->queue_incoming("0.12,0.1,0.04,0.2\n0.13,0.1,0.03,0.2\n");
    link.poll(100.2);
    PENDULUM_CHECK(link.send_set_controller(ControllerKind::Lqr).has_value());
    PENDULUM_CHECK(link.send(CommandKind::SwingUp).has_value());
    port->queue_incoming("ack,1,1\nack,2,0,busy now\nmode,swing_up\n0.2,0.0,0.5,1.0\nfault,motor_stall\n");
    link.poll(100.4);
    PENDULUM_CHECK(link.emergency_stop().has_value());
    port->queue_incoming("mode,emergency_stop\n");
    link.poll(100.6);
    recorder.update(101.8);
    PENDULUM_CHECK(recorder.sample_count() == 3);

    // The periodic flush made the data readable while the recording is still running.
    PENDULUM_CHECK(read_file(file_path).find("emergency_stop") != std::string::npos);

    link.disconnect();
    recorder.stop();
    PENDULUM_CHECK(!recorder.is_recording());
    PENDULUM_CHECK(recorder.error().empty());

    SessionReplay replay;
    const ReplayLoadResult loaded = replay.load(file_path);
    PENDULUM_CHECK(loaded.is_loaded);
    PENDULUM_CHECK(loaded.skipped_row_count == 0);

    // The log holds what the link saw since connecting; the file only what came after start().
    const SessionData& recorded = replay.data();
    PENDULUM_CHECK(recorded.samples.size() == 3);
    PENDULUM_CHECK(log.data().samples.size() == 4);
    for (std::size_t index = 0; index < recorded.samples.size(); ++index) {
        const Telemetry& original = log.data().samples[index + 1];
        PENDULUM_CHECK_NEAR(recorded.samples[index].cart_position_meters,
                            original.cart_position_meters, kTolerance);
        PENDULUM_CHECK_NEAR(recorded.samples[index].rod_angle_radians, original.rod_angle_radians,
                            kTolerance);
        PENDULUM_CHECK_NEAR(recorded.samples[index].time_seconds, original.time_seconds - 100.0,
                            kTolerance);
    }
    // Events: the start state (mode idle), then every logged event after the start.
    std::size_t first_logged_after_start = 0;
    while (first_logged_after_start < log.data().events.size() &&
           log.data().events[first_logged_after_start].time_seconds < 100.0 + kTolerance) {
        ++first_logged_after_start;
    }
    PENDULUM_CHECK(recorded.events.size() == log.data().events.size() - first_logged_after_start + 1);
    PENDULUM_CHECK(std::holds_alternative<ModeLine>(recorded.events.front().payload));
    for (std::size_t index = 1; index < recorded.events.size(); ++index) {
        const SessionEvent& original = log.data().events[first_logged_after_start + index - 1];
        PENDULUM_CHECK(recorded.events[index].payload.index() == original.payload.index());
        PENDULUM_CHECK_NEAR(recorded.events[index].time_seconds, original.time_seconds - 100.0,
                            kTolerance);
    }
    bool has_rejected_ack = false;
    bool has_link_closed = false;
    for (const SessionEvent& event : recorded.events) {
        if (const auto* ack = std::get_if<Ack>(&event.payload)) {
            has_rejected_ack = has_rejected_ack || (!ack->is_accepted && ack->reason == "busy now");
        }
        if (const auto* fault = std::get_if<FaultLine>(&event.payload)) {
            has_link_closed = has_link_closed || fault->name == kLinkClosedFaultName;
        }
    }
    PENDULUM_CHECK(has_rejected_ack);
    PENDULUM_CHECK(has_link_closed);

    link.remove_observer(&log);
    link.remove_observer(&recorder);
    std::filesystem::remove_all(test_folder());
}

void test_start_state_and_inactive_recorder() {
    std::filesystem::remove_all(test_folder());
    const std::filesystem::path file_path = test_folder() / "start_state.csv";
    SessionRecorder recorder;
    recorder.on_telemetry(Telemetry{}); // ignored while not recording
    PENDULUM_CHECK(recorder.sample_count() == 0);

    PENDULUM_CHECK(recorder.start(file_path, 5.0,
                                  RecordingStartState{PendulumMode::Stabilize, ControllerKind::Rl}));
    recorder.on_telemetry(Telemetry{0.0, 0.0, 0.0, 0.0, 5.5});
    recorder.on_telemetry(Telemetry{0.0, 0.0, 0.0, 0.0, 4.9}); // before the origin: time clamps to 0
    recorder.stop();
    SessionReplay replay;
    PENDULUM_CHECK(replay.load(file_path).is_loaded);
    PENDULUM_CHECK(replay.data().samples.size() == 2);
    PENDULUM_CHECK_NEAR(replay.data().samples.front().time_seconds, 0.0, kTolerance);
    PENDULUM_CHECK(replay.data().events.size() == 3); // mode + synthetic controller command and ack
    const auto* controller_command = std::get_if<Command>(&replay.data().events[1].payload);
    PENDULUM_CHECK(controller_command != nullptr && controller_command->controller == ControllerKind::Rl);
    std::filesystem::remove_all(test_folder());
}

void test_write_errors_become_a_status() {
    std::filesystem::remove_all(test_folder());
    std::filesystem::create_directories(test_folder());
    // A file where the folder should be makes creating the recording fail.
    const std::filesystem::path blocker = test_folder() / "blocker";
    PENDULUM_CHECK(write_text_file(blocker, "x").empty());
    SessionRecorder recorder;
    PENDULUM_CHECK(!recorder.start(blocker / "recording.csv", 0.0, RecordingStartState{}));
    PENDULUM_CHECK(!recorder.is_recording());
    PENDULUM_CHECK(!recorder.error().empty());
    PENDULUM_CHECK(!write_text_file(blocker / "out.csv", "x").empty());
    recorder.on_telemetry(Telemetry{}); // must stay harmless
    std::filesystem::remove_all(test_folder());
}

void test_recordings_folder_helpers() {
    std::filesystem::remove_all(test_folder());
    PENDULUM_CHECK(list_recording_files(test_folder()).empty()); // missing folder
    std::tm time{};
    time.tm_year = 126;
    time.tm_mon = 11;
    time.tm_mday = 1;
    time.tm_hour = 9;
    time.tm_min = 5;
    time.tm_sec = 7;
    PENDULUM_CHECK(timestamped_file_name(kRecordingFilePrefix, time) == "pendulum_20261201_090507.csv");
    PENDULUM_CHECK(write_text_file(test_folder() / "pendulum_20261201_090507.csv", "a").empty());
    PENDULUM_CHECK(write_text_file(test_folder() / "pendulum_20261201_100000.csv", "a").empty());
    PENDULUM_CHECK(write_text_file(test_folder() / "comparison_20261201_100000.csv", "a").empty());
    PENDULUM_CHECK(write_text_file(test_folder() / "notes.txt", "a").empty());
    const std::vector<std::string> names = list_recording_files(test_folder());
    PENDULUM_CHECK(names.size() == 2);
    PENDULUM_CHECK(names.front() == "pendulum_20261201_100000.csv"); // newest first
    std::filesystem::remove_all(test_folder());
}

void test_observer_management() {
    auto fake_port = std::make_unique<FakeSerialPort>();
    FakeSerialPort* port = fake_port.get();
    PendulumLink link{std::move(fake_port)};
    SessionLog log;
    link.add_observer(&log);
    link.add_observer(&log); // adding twice does not double the events
    link.add_observer(nullptr);
    PENDULUM_CHECK(link.connect("COM_TEST"));
    port->queue_incoming(kTelemetryLine);
    link.poll(1.0);
    PENDULUM_CHECK(log.data().samples.size() == 1);
    link.remove_observer(&log);
    port->queue_incoming(kTelemetryLine);
    link.poll(1.1);
    PENDULUM_CHECK(log.data().samples.size() == 1);
    log.clear();
    PENDULUM_CHECK(log.data().samples.empty() && !log.is_full());
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("rows round trip", test_rows_round_trip);
    run_test("bad rows", test_bad_rows_are_rejected);
    run_test("malformed files", test_malformed_files_are_handled);
    run_test("seek and playback", test_seek_and_playback);
    run_test("recorder round trip", test_recorder_round_trip_through_a_link);
    run_test("start state", test_start_state_and_inactive_recorder);
    run_test("write errors", test_write_errors_become_a_status);
    run_test("recordings folder", test_recordings_folder_helpers);
    run_test("observers", test_observer_management);
    return pendulum::gui::testing::finish_tests();
}

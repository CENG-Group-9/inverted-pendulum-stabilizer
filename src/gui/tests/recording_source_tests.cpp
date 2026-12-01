#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>

#include "core/pendulum_link.h"
#include "core/recording_format.h"
#include "core/recordings_folder.h"
#include "core/session_log.h"
#include "core/session_recorder.h"
#include "core/session_replay.h"
#include "core/simulated_serial_port.h"
#include "fake_serial_port.h"
#include "test_support.h"

using namespace pendulum::gui;
using pendulum::gui::testing::FakeSerialPort;

namespace {
std::filesystem::path test_folder() {
    return std::filesystem::temp_directory_path() / "pendulum_recording_source_tests";
}

ReplayLoadResult load_text(SessionReplay& replay, const std::string& text) {
    std::istringstream stream{text};
    return replay.load_from_stream(stream, "memory.csv");
}

void test_header_carries_the_source_and_old_files_load() {
    PENDULUM_CHECK(recording_header_text("simulation").starts_with(
        "#pendulum_recording,version=1,source=simulation\n"));
    PENDULUM_CHECK(recording_header_text("serial:COM7").find("source=serial:COM7") !=
                   std::string::npos);
    PENDULUM_CHECK(recording_header_text("a,b\n").find("source=a b ") != std::string::npos);

    SessionReplay replay;
    const std::string row = encode_telemetry_row(Telemetry{0.0, 0.0, 0.0, 0.0, 1.0});
    PENDULUM_CHECK(load_text(replay, recording_header_text("simulation") + row).is_loaded);
    PENDULUM_CHECK(replay.source() == "simulation");
    PENDULUM_CHECK(load_text(replay, recording_header_text("serial:COM7") + row).is_loaded);
    PENDULUM_CHECK(replay.source() == "serial:COM7");

    // A version 1 file from before the source field is still accepted, as unknown.
    const std::string columns = recording_header_text().substr(recording_header_text().find('\n') + 1);
    PENDULUM_CHECK(load_text(replay, "#pendulum_recording,version=1\n" + columns + row).is_loaded);
    PENDULUM_CHECK(replay.source() == "unknown");
    // A later version is still refused, with or without a source.
    PENDULUM_CHECK(!load_text(replay, "#pendulum_recording,version=2,source=simulation\n" + columns + row)
                        .is_loaded);
}

void test_link_reports_its_source_and_names_recordings() {
    auto fake_port = std::make_unique<FakeSerialPort>();
    PendulumLink link{std::move(fake_port)};
    PENDULUM_CHECK(link.source().empty());
    PENDULUM_CHECK(link.connect("COM7"));
    PENDULUM_CHECK(link.source() == "serial:COM7");
    PENDULUM_CHECK(recording_prefix_for_source(link.source()) == kRecordingFilePrefix);
    PENDULUM_CHECK(recording_prefix_for_source(kSimulationSource) == "sim_");

    double now_seconds{10.0};
    PendulumLink simulated{std::make_unique<SimulatedSerialPort>([&now_seconds] { return now_seconds; })};
    SessionLog log;
    simulated.add_observer(&log);
    PENDULUM_CHECK(simulated.connect(kSimulationPortName));
    PENDULUM_CHECK(simulated.source() == kSimulationSource);
    PENDULUM_CHECK(log.data().source == kSimulationSource);
    simulated.remove_observer(&log);

    std::filesystem::remove_all(test_folder());
    PENDULUM_CHECK(write_text_file(test_folder() / "sim_20261201_090507.csv", "a").empty());
    PENDULUM_CHECK(list_recording_files(test_folder()).size() == 1);
    std::filesystem::remove_all(test_folder());
}

void test_recorder_writes_the_source() {
    std::filesystem::remove_all(test_folder());
    const std::filesystem::path file_path = test_folder() / "source.csv";
    SessionRecorder recorder;
    RecordingStartState start_state;
    start_state.source = kSimulationSource;
    PENDULUM_CHECK(recorder.start(file_path, 0.0, start_state));
    recorder.on_telemetry(Telemetry{0.0, 0.0, 0.0, 0.0, 0.5});
    recorder.stop();
    SessionReplay replay;
    PENDULUM_CHECK(replay.load(file_path).is_loaded);
    PENDULUM_CHECK(replay.source() == kSimulationSource);
    std::filesystem::remove_all(test_folder());
}

void test_same_name_is_never_overwritten() {
    std::filesystem::remove_all(test_folder());
    const std::filesystem::path file_path = test_folder() / "pendulum_20261201_090507.csv";
    SessionRecorder first;
    PENDULUM_CHECK(first.start(file_path, 0.0, RecordingStartState{}));
    first.on_telemetry(Telemetry{0.0, 0.0, 0.0, 0.0, 0.5});
    first.stop();
    const auto first_size = std::filesystem::file_size(file_path);

    SessionRecorder second;
    PENDULUM_CHECK(second.start(file_path, 0.0, RecordingStartState{}));
    PENDULUM_CHECK(second.file_name() == "pendulum_20261201_090507_2.csv");
    second.stop();
    SessionRecorder third;
    PENDULUM_CHECK(third.start(file_path, 0.0, RecordingStartState{}));
    PENDULUM_CHECK(third.file_name() == "pendulum_20261201_090507_3.csv");
    third.stop();
    PENDULUM_CHECK(std::filesystem::file_size(file_path) == first_size); // untouched
    PENDULUM_CHECK(list_recording_files(test_folder()).size() == 3);
    std::filesystem::remove_all(test_folder());
}

void test_recorder_stops_at_the_size_limit() {
    std::filesystem::remove_all(test_folder());
    SessionRecorder recorder;
    recorder.set_maximum_file_bytes(400);
    PENDULUM_CHECK(recorder.start(test_folder() / "big.csv", 0.0, RecordingStartState{}));
    for (int index = 0; index < 100 && recorder.is_recording(); ++index) {
        recorder.on_telemetry(Telemetry{0.0, 0.0, 0.0, 0.0, 0.01 * index});
    }
    PENDULUM_CHECK(!recorder.is_recording());
    PENDULUM_CHECK(recorder.error().find("size limit") != std::string::npos);
    const std::size_t count_at_stop = recorder.sample_count();
    recorder.on_telemetry(Telemetry{}); // harmless afterwards
    PENDULUM_CHECK(recorder.sample_count() == count_at_stop);
    std::filesystem::remove_all(test_folder());
}

void test_replay_refuses_a_huge_file() {
    std::filesystem::remove_all(test_folder());
    std::filesystem::create_directories(test_folder());
    const std::filesystem::path file_path = test_folder() / "huge.csv";
    {
        std::ofstream file{file_path, std::ios::binary};
        file << recording_header_text("simulation");
    }
    std::error_code error;
    std::filesystem::resize_file(file_path, kMaximumReplayFileBytes + 1, error);
    PENDULUM_CHECK(!error);
    SessionReplay replay;
    const ReplayLoadResult result = replay.load(file_path);
    PENDULUM_CHECK(!result.is_loaded);
    PENDULUM_CHECK(result.error.find("too large") != std::string::npos);
    PENDULUM_CHECK(!replay.is_loaded());
    std::filesystem::remove_all(test_folder());
}
} // namespace

int main() {
    using pendulum::gui::testing::run_test;
    run_test("header source", test_header_carries_the_source_and_old_files_load);
    run_test("link source", test_link_reports_its_source_and_names_recordings);
    run_test("recorder source", test_recorder_writes_the_source);
    run_test("no overwrite", test_same_name_is_never_overwritten);
    run_test("size limit", test_recorder_stops_at_the_size_limit);
    run_test("replay size cap", test_replay_refuses_a_huge_file);
    return pendulum::gui::testing::finish_tests();
}

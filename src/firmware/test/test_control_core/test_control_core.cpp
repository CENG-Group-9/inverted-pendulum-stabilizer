#include <unity.h>

#include "core/control_core.h"

using namespace pendulum::firmware;

namespace {

constexpr std::int32_t kCartCountsPerRevolution{440};
constexpr std::int32_t kPendulumCountsPerRevolution{2400};
constexpr float kTick{0.005F};
constexpr float kFakeDuty{0.30F};

class FakeController final : public IController {
public:
    float compute_duty_ratio(const PlantState& /*state*/) override { return duty_ratio; }
    void reset() override { ++reset_count; }
    void on_operator_command(OperatorCommand command) override { last_command = command; }

    float duty_ratio{kFakeDuty};
    int reset_count{0};
    OperatorCommand last_command{OperatorCommand::None};
};

ControlCoreConfig make_config(bool are_sensors_calibrated, bool is_pendulum_required = true) {
    return ControlCoreConfig{
        kCartCountsPerRevolution,
        1,
        kPendulumCountsPerRevolution,
        1,
        0.0F,
        // konum 10 rad, hız 60 rad/s, durma duty 0.25, durma hızı 0.5, durma süresi 1 s, komut zaman aşımı 10 s
        SafetyLimits{10.0F, 60.0F, 0.25F, 0.5F, 1.0F, 10.0F, 2},
        SupervisorLimits{0.2F, 0.5F, are_sensors_calibrated, is_pendulum_required},
    };
}

// Sarkaç Z'si onaylandıktan sonra referans sayım; testlerdeki sarkaç sayımları buna göredir
constexpr std::int32_t kPendulumReference{kPendulumCountsPerRevolution};

ControlInputs make_inputs(OperatorCommand command, std::int32_t pendulum_offset_count = 0, std::int32_t cart_raw_count = 0,
                          float applied_duty_ratio = 0.0F, float elapsed_seconds = kTick) {
    return ControlInputs{cart_raw_count,
                         kPendulumReference + pendulum_offset_count,
                         IndexReading{2U, kPendulumReference},
                         applied_duty_ratio,
                         command,
                         false,
                         false,
                         elapsed_seconds};
}

// İlk Z aday, tam tur sonraki ikinci Z onaylar; sonrasında açı bilinir
void prime_pendulum(ControlCore& core) {
    ControlInputs first{make_inputs(OperatorCommand::None)};
    first.pendulum_raw_count = 0;
    first.pendulum_index = IndexReading{1U, 0};
    static_cast<void>(core.step(first));
    static_cast<void>(core.step(make_inputs(OperatorCommand::None)));
}

} // namespace

void setUp() {}
void tearDown() {}

void test_boot_is_disarmed_with_motor_off() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    const auto outputs{core.step(make_inputs(OperatorCommand::None))};
    TEST_ASSERT_EQUAL(ControlMode::Disarmed, outputs.mode);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, outputs.target_duty_ratio);
}

void test_start_is_rejected_when_sensors_not_calibrated() {
    FakeController controller;
    ControlCore core{make_config(false), controller};
    prime_pendulum(core);
    const auto outputs{core.step(make_inputs(OperatorCommand::Start))};
    TEST_ASSERT_EQUAL(StartRejection::SensorsNotCalibrated, outputs.start_rejection);
    TEST_ASSERT_EQUAL(ControlMode::Disarmed, outputs.mode);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_start_is_rejected_when_angle_unknown() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    ControlInputs inputs{make_inputs(OperatorCommand::Start)};
    inputs.pendulum_index = IndexReading{0U, 0};
    const auto outputs{core.step(inputs)};
    TEST_ASSERT_EQUAL(StartRejection::AngleUnknown, outputs.start_rejection);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_start_is_rejected_outside_start_window() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    // 600 sayım = çeyrek tur = pi/2 rad, başlatma penceresinin çok dışında
    const auto outputs{core.step(make_inputs(OperatorCommand::Start, 600))};
    TEST_ASSERT_EQUAL(StartRejection::OutsideStartWindow, outputs.start_rejection);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_start_inside_window_runs_and_applies_controller_output() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    const auto outputs{core.step(make_inputs(OperatorCommand::Start))};
    TEST_ASSERT_EQUAL(ControlMode::Running, outputs.mode);
    TEST_ASSERT_TRUE(outputs.motor_enabled);
    TEST_ASSERT_EQUAL_FLOAT(kFakeDuty, outputs.target_duty_ratio);
    TEST_ASSERT_EQUAL_INT(1, controller.reset_count);
}

void test_motor_test_profile_starts_without_pendulum_or_calibration() {
    FakeController controller;
    ControlCore core{make_config(false, false), controller};
    ControlInputs inputs{make_inputs(OperatorCommand::Start)};
    inputs.pendulum_index = IndexReading{0U, 0};
    const auto outputs{core.step(inputs)};
    TEST_ASSERT_EQUAL(ControlMode::Running, outputs.mode);
    TEST_ASSERT_TRUE(outputs.motor_enabled);
    TEST_ASSERT_EQUAL_FLOAT(kFakeDuty, outputs.target_duty_ratio);
}

void test_motor_test_profile_ignores_pendulum_angle() {
    FakeController controller;
    ControlCore core{make_config(false, false), controller};
    ControlInputs start{make_inputs(OperatorCommand::Start)};
    start.pendulum_index = IndexReading{0U, 0};
    static_cast<void>(core.step(start));
    ControlInputs far{make_inputs(OperatorCommand::None, 600)};
    far.pendulum_index = IndexReading{0U, 0};
    const auto outputs{core.step(far)};
    TEST_ASSERT_EQUAL(ControlMode::Running, outputs.mode);
}

void test_motor_test_profile_still_enforces_cart_travel_limit() {
    FakeController controller;
    ControlCore core{make_config(false, false), controller};
    ControlInputs start{make_inputs(OperatorCommand::Start)};
    start.pendulum_index = IndexReading{0U, 0};
    static_cast<void>(core.step(start));
    ControlInputs far{make_inputs(OperatorCommand::None, 0, 3 * kCartCountsPerRevolution)};
    far.pendulum_index = IndexReading{0U, 0};
    const auto outputs{core.step(far)};
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, outputs.safety_fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_jog_commands_reach_the_controller_only_while_running() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::JogRight)));
    TEST_ASSERT_EQUAL(OperatorCommand::None, controller.last_command);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    static_cast<void>(core.step(make_inputs(OperatorCommand::JogLeft)));
    TEST_ASSERT_EQUAL(OperatorCommand::JogLeft, controller.last_command);
}

void test_stop_disarms_and_cuts_motor() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    const auto outputs{core.step(make_inputs(OperatorCommand::Stop))};
    TEST_ASSERT_EQUAL(ControlMode::Disarmed, outputs.mode);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, outputs.target_duty_ratio);
}

void test_pendulum_fall_faults_and_needs_explicit_clear() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    // 400 sayım = 1.05 rad > düşme sınırı 0.5 rad
    auto outputs{core.step(make_inputs(OperatorCommand::None, 400))};
    TEST_ASSERT_EQUAL(ControlMode::Faulted, outputs.mode);
    TEST_ASSERT_EQUAL(ControlFault::PendulumFell, outputs.fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);

    // Sarkaç yerine dönse bile hata kendiliğinden temizlenmez
    outputs = core.step(make_inputs(OperatorCommand::None, 0));
    TEST_ASSERT_EQUAL(ControlMode::Faulted, outputs.mode);
    TEST_ASSERT_FALSE(outputs.motor_enabled);

    // Start komutu da Faulted modunu aşamaz
    outputs = core.step(make_inputs(OperatorCommand::Start, 0));
    TEST_ASSERT_EQUAL(ControlMode::Faulted, outputs.mode);

    outputs = core.step(make_inputs(OperatorCommand::ClearFault, 0));
    TEST_ASSERT_EQUAL(ControlMode::Disarmed, outputs.mode);
    TEST_ASSERT_EQUAL(ControlFault::None, outputs.fault);
}

void test_cart_travel_limit_trips_safety() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    // 3 tur = 18.8 rad > 10 rad
    const auto outputs{core.step(make_inputs(OperatorCommand::None, 0, 3 * kCartCountsPerRevolution))};
    TEST_ASSERT_EQUAL(ControlMode::Faulted, outputs.mode);
    TEST_ASSERT_EQUAL(ControlFault::Safety, outputs.fault);
    TEST_ASSERT_EQUAL(SafetyFault::PositionLimit, outputs.safety_fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_clear_fault_rezeroes_cart_position() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    const std::int32_t far_count{3 * kCartCountsPerRevolution};
    static_cast<void>(core.step(make_inputs(OperatorCommand::None, 0, far_count)));
    // Araba elle ortaya alındı: aynı ham sayım artık yeni sıfırdır
    const auto outputs{core.step(make_inputs(OperatorCommand::ClearFault, 0, far_count))};
    TEST_ASSERT_EQUAL(ControlMode::Disarmed, outputs.mode);
    TEST_ASSERT_EQUAL(SafetyFault::None, outputs.safety_fault);
}

void test_loop_overrun_faults() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlInputs inputs{make_inputs(OperatorCommand::None)};
    inputs.has_loop_overrun = true;
    const auto outputs{core.step(inputs)};
    TEST_ASSERT_EQUAL(ControlFault::LoopOverrun, outputs.fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_sensor_failure_faults() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlInputs inputs{make_inputs(OperatorCommand::None)};
    inputs.has_sensor_failure = true;
    const auto outputs{core.step(inputs)};
    TEST_ASSERT_EQUAL(ControlFault::SensorFailure, outputs.fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_operator_timeout_stops_motor_without_heartbeat() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlOutputs outputs{};
    for (int step_index{0}; step_index < 12; ++step_index) {
        outputs = core.step(make_inputs(OperatorCommand::None, 0, 0, 0.20F, 1.0F));
    }
    TEST_ASSERT_EQUAL(SafetyFault::CommandTimeout, outputs.safety_fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

void test_idle_motor_never_times_out_waiting_for_operator() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlOutputs outputs{};
    for (int step_index{0}; step_index < 100; ++step_index) {
        outputs = core.step(make_inputs(OperatorCommand::None, 0, 0, 0.0F, 1.0F));
    }
    TEST_ASSERT_EQUAL(SafetyFault::None, outputs.safety_fault);
    TEST_ASSERT_EQUAL(ControlMode::Running, outputs.mode);
}

void test_heartbeat_keeps_motor_running() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlOutputs outputs{};
    for (int step_index{0}; step_index < 30; ++step_index) {
        const OperatorCommand command{step_index % 5 == 0 ? OperatorCommand::Heartbeat : OperatorCommand::None};
        outputs = core.step(make_inputs(command, 0, 0, 0.20F, 1.0F));
    }
    TEST_ASSERT_EQUAL(ControlMode::Running, outputs.mode);
    TEST_ASSERT_TRUE(outputs.motor_enabled);
}

void test_stalled_motor_trips_after_timeout() {
    FakeController controller;
    ControlCore core{make_config(true), controller};
    prime_pendulum(core);
    static_cast<void>(core.step(make_inputs(OperatorCommand::Start)));
    ControlOutputs outputs{};
    for (int step_index{0}; step_index < 15; ++step_index) {
        outputs = core.step(make_inputs(OperatorCommand::Heartbeat, 0, 0, 0.30F, 0.1F));
    }
    TEST_ASSERT_EQUAL(SafetyFault::StallOrEncoderFailure, outputs.safety_fault);
    TEST_ASSERT_FALSE(outputs.motor_enabled);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_boot_is_disarmed_with_motor_off);
    RUN_TEST(test_start_is_rejected_when_sensors_not_calibrated);
    RUN_TEST(test_start_is_rejected_when_angle_unknown);
    RUN_TEST(test_start_is_rejected_outside_start_window);
    RUN_TEST(test_start_inside_window_runs_and_applies_controller_output);
    RUN_TEST(test_motor_test_profile_starts_without_pendulum_or_calibration);
    RUN_TEST(test_motor_test_profile_ignores_pendulum_angle);
    RUN_TEST(test_motor_test_profile_still_enforces_cart_travel_limit);
    RUN_TEST(test_jog_commands_reach_the_controller_only_while_running);
    RUN_TEST(test_stop_disarms_and_cuts_motor);
    RUN_TEST(test_pendulum_fall_faults_and_needs_explicit_clear);
    RUN_TEST(test_cart_travel_limit_trips_safety);
    RUN_TEST(test_clear_fault_rezeroes_cart_position);
    RUN_TEST(test_loop_overrun_faults);
    RUN_TEST(test_sensor_failure_faults);
    RUN_TEST(test_operator_timeout_stops_motor_without_heartbeat);
    RUN_TEST(test_idle_motor_never_times_out_waiting_for_operator);
    RUN_TEST(test_heartbeat_keeps_motor_running);
    RUN_TEST(test_stalled_motor_trips_after_timeout);
    return UNITY_END();
}

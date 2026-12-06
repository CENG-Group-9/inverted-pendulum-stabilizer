#pragma once

#include <array>
#include <cstdint>

// ==== SafetyMonitor ====

namespace pendulum::firmware {

enum class SafetyFault {
    None,
    InvalidMeasurement,
    PositionLimit,
    Overspeed,
    StallOrEncoderFailure,
    CommandTimeout,
    EncoderCountLoss,
};

struct SafetyLimits {
    // Başlangıç konumuna göre izin verilen mutlak konum
    float max_position_radians;
    float max_speed_radians_per_second;
    // Bu duty'nin üstünde mil dönmüyorsa motor sıkışmış ya da encoder bozuk sayılır
    float stall_duty_ratio_threshold;
    float stall_speed_radians_per_second;
    float stall_timeout_seconds;
    // Bu süre boyunca yeni komut gelmezse motor kesilir
    float command_timeout_seconds;
    // İki Z darbesi arasında kabul edilen en fazla sayım sapması
    std::int32_t max_index_error_counts{2};
};

struct SafetyInput {
    float position_radians;
    float speed_radians_per_second;
    float applied_duty_ratio;
    // Sarkaç encoder'ının Z kontrolünden gelen sapma; Z yoksa 0
    std::int32_t index_error_counts{0};
};

// Güvenlik kararlarını verir; ilk hata kilitlenir ve reset() ile temizlenir
class SafetyMonitor final {
public:
    explicit SafetyMonitor(const SafetyLimits& limits);

    // Yeni geçerli komut geldiğini bildirir
    void feed_command_watchdog();

    // Ölçümü değerlendirir ve (kilitli) hata durumunu döndürür
    [[nodiscard]] SafetyFault evaluate(const SafetyInput& input, float elapsed_seconds);

    [[nodiscard]] SafetyFault fault() const;
    [[nodiscard]] bool has_fault() const;
    void reset();

private:
    SafetyLimits limits_;
    SafetyFault fault_{SafetyFault::None};
    float seconds_since_command_{0.0F};
    float seconds_stalled_{0.0F};
};

[[nodiscard]] const char* to_string(SafetyFault fault);

} // namespace pendulum::firmware

// ==== ControlSupervisor ====

namespace pendulum::firmware {

enum class OperatorCommand {
    None,
    // Operatörün (GUI ya da konsol) hâlâ bağlı olduğunu bildirir
    Heartbeat,
    Start,
    Stop,
    ClearFault,
    // Manuel profil: yön ve hız komutları
    JogRight,
    JogLeft,
    SpeedUp,
    SpeedDown,
};

enum class ControlMode {
    Disarmed,
    Running,
    Faulted,
};

enum class ControlFault {
    None,
    Safety,
    PendulumFell,
    LoopOverrun,
    SensorFailure,
};

enum class StartRejection {
    None,
    SensorsNotCalibrated,
    AngleUnknown,
    OutsideStartWindow,
};

struct SupervisorLimits {
    // Başlatmak için sarkaç dik yukarıdan en fazla bu kadar sapmış olabilir
    float start_window_radians;
    // Çalışırken bu sapma aşılırsa sarkaç düştü kabul edilir
    float fall_limit_radians;
    // Sensör sıfırları ölçülüp doğrulanmadan hiçbir zaman başlatılmaz
    bool are_sensors_calibrated;
    // false ise (motor testi) sarkaç koşulları aranmaz; denge profilinde true olmalıdır
    bool is_pendulum_required{true};
};

struct SupervisorInput {
    OperatorCommand command;
    bool is_angle_known;
    float pendulum_angle_radians;
    SafetyFault safety_fault;
    bool has_loop_overrun;
    bool has_sensor_failure;
};

struct SupervisorDecision {
    ControlMode mode;
    ControlFault fault;
    StartRejection start_rejection;
};

// Çalışma modunu yönetir: motor yalnız Running modunda ve tüm koşullar sağlanırken çalışır
class ControlSupervisor final {
public:
    explicit ControlSupervisor(const SupervisorLimits& limits);

    [[nodiscard]] SupervisorDecision update(const SupervisorInput& input);

    [[nodiscard]] ControlMode mode() const;
    [[nodiscard]] ControlFault fault() const;

private:
    [[nodiscard]] StartRejection check_start_conditions(const SupervisorInput& input) const;
    void enter_fault(ControlFault fault);

    SupervisorLimits limits_;
    ControlMode mode_{ControlMode::Disarmed};
    ControlFault fault_{ControlFault::None};
};

[[nodiscard]] const char* to_string(ControlMode mode);
[[nodiscard]] const char* to_string(ControlFault fault);
[[nodiscard]] const char* to_string(StartRejection rejection);

} // namespace pendulum::firmware

// ==== PlantState ====

namespace pendulum::firmware {

// Denetleyicinin gördüğü durum vektörü; birimler ve işaretler LQR kazancıyla birebir uyuşmalıdır
struct PlantState {
    // Araba konumu: çıkış milinin başlangıca göre dönüşü
    float cart_shaft_position_radians;
    float cart_shaft_speed_radians_per_second;
    // 0 = dik yukarı
    float pendulum_angle_radians;
    float pendulum_speed_radians_per_second;
};

} // namespace pendulum::firmware

// ==== IController ====

namespace pendulum::firmware {

// Her denetleyicinin (LQR, RL, ...) uyması gereken arayüz
class IController {
public:
    virtual ~IController() = default;

    // -1.0 tam geri, +1.0 tam ileri duty oranı döndürür
    [[nodiscard]] virtual float compute_duty_ratio(const PlantState& state) = 0;
    // Denetleyicinin iç durumunu sıfırlar; her başlatmada çağrılır
    virtual void reset() = 0;
    // Çalışırken gelen operatör komutları; komut kullanmayan denetleyiciler yok sayar
    virtual void on_operator_command(OperatorCommand /*command*/) {}
    // Her kontrol adımında çalışırken geçen süreyi bildirir; zamana bağlı denetleyiciler kullanır
    virtual void advance_time(float /*elapsed_seconds*/) {}
    // Operatörün seçtiği hız seviyesi (0..1); hız seçimi olmayan denetleyiciler 0 döndürür
    [[nodiscard]] virtual float speed_setting_ratio() const { return 0.0F; }

protected:
    IController() = default;
    IController(const IController&) = delete;
    IController& operator=(const IController&) = delete;
    IController(IController&&) = delete;
    IController& operator=(IController&&) = delete;
};

} // namespace pendulum::firmware

// ==== StateFeedbackController (LQR) ====

namespace pendulum::firmware {

// u = -K * x; kazançlar "duty oranı / durum birimi" cinsinden verilir
class StateFeedbackController final : public IController {
public:
    using Gains = std::array<float, 4>;

    explicit StateFeedbackController(const Gains& gains);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;

private:
    Gains gains_;
};

} // namespace pendulum::firmware

// ==== JogController ====

namespace pendulum::firmware {

struct JogConfig {
    // Hız seviyeleri: en düşük başlangıç değeri ve en yüksek sınır
    float min_duty_ratio;
    float max_duty_ratio;
    // Yukarı/aşağı komutu başına duty değişimi
    float duty_step_ratio;
    // Konum sınırı (başlangıca göre, çıkış mili radyanı); motor burada durur
    float travel_limit_radians;
    // Sınıra bu kadar yaklaşınca hız doğrusal olarak sıfıra iner
    float taper_radians;
    // Son yön komutundan bu kadar süre sonra yeni komut gelmezse motor durur (tuş bırakıldı sayılır)
    float hold_timeout_seconds{0.6F};
    // false ise konum sınırı uygulanmaz; motor yalnızca tuş basılı tutuldukça gider
    bool is_travel_limited{true};
};

// Manuel sürüş: yön ve hız komutla seçilir, sınıra yaklaşırken hız düşer, sınırda motor durur
class JogController final : public IController {
public:
    explicit JogController(const JogConfig& config);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;
    void on_operator_command(OperatorCommand command) override;
    void advance_time(float elapsed_seconds) override;

    // Seçili hız seviyesi (0..1)
    [[nodiscard]] float duty_ratio() const;
    [[nodiscard]] float speed_setting_ratio() const override;

private:
    JogConfig config_;
    // +1 sağ, -1 sol, 0 duruyor
    float direction_{0.0F};
    float seconds_since_direction_command_{0.0F};
    float duty_ratio_;
};

} // namespace pendulum::firmware

// ==== SweepController ====

namespace pendulum::firmware {

struct SweepConfig {
    // Her iki yönde uygulanan duty oranının büyüklüğü
    float duty_ratio;
    // Araba bu konuma (başlangıca göre, çıkış mili radyanı) varınca yön değiştirir
    float turnaround_position_radians;
};

// Motor testi: önce artı yöne gider, ±dönüş konumunda yön değiştirir ve sağa sola gidip gelir
class SweepController final : public IController {
public:
    explicit SweepController(const SweepConfig& config);

    [[nodiscard]] float compute_duty_ratio(const PlantState& state) override;
    void reset() override;

private:
    SweepConfig config_;
    float direction_{1.0F};
};

} // namespace pendulum::firmware

// ==== ShaftTracker ====

namespace pendulum::firmware {

struct ShaftState {
    float position_radians;
    float speed_radians_per_second;
};

// Ham encoder sayımını çıkış mili açısına ve süzülmüş hıza çevirir; donanımdan bağımsızdır
class ShaftTracker final {
public:
    // direction_sign +1 veya -1 olmalıdır; başka değerler +1 sayılır
    ShaftTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign);

    // İlk çağrı konum sıfırını belirler; sonrakiler hız süzgecini günceller
    [[nodiscard]] ShaftState update(std::int32_t raw_count, float elapsed_seconds);

    // Sıfır noktasını unutur; bir sonraki update() yeni sıfırı belirler
    void rezero();

    [[nodiscard]] float radians_per_count() const;

private:
    float radians_per_count_;
    std::int32_t direction_sign_;
    bool is_initialized_{false};
    std::int32_t zero_count_{0};
    std::int32_t previous_count_{0};
    float filtered_speed_radians_per_second_{0.0F};
};

} // namespace pendulum::firmware

// ==== PendulumAngleTracker ====

namespace pendulum::firmware {

// Encoder'ın Z (indeks) darbesinden gelen bilgi
struct IndexReading {
    // Z darbesi geldikçe artar; sıfır "henüz gelmedi" demektir
    std::uint32_t event_count;
    // Son Z darbesi anındaki ham sayım
    std::int32_t count_at_event;
};

struct PendulumState {
    // Z onaylanana (iki Z arası tam tur) kadar açı bilinmez; bu durumda angle_radians anlamsızdır
    bool is_angle_known;
    // 0 = dik yukarı, aralık [-pi, pi)
    float angle_radians;
    float speed_radians_per_second;
    // Ardışık iki Z arasında kaybolan ya da fazladan sayılan sayım (0 olmalı)
    std::int32_t index_error_counts;
};

// Göreli encoder sayımını Z darbesiyle mutlak sarkaç açısına çevirir; donanımdan bağımsızdır
class PendulumAngleTracker final {
public:
    PendulumAngleTracker(std::int32_t counts_per_revolution, std::int32_t direction_sign,
                         float index_angle_radians);

    [[nodiscard]] PendulumState update(std::int32_t raw_count, const IndexReading& index,
                                       float elapsed_seconds);

private:
    void handle_index_event(std::int32_t count_at_event);

    std::int32_t counts_per_revolution_;
    std::int32_t direction_sign_;
    float index_angle_radians_;
    ShaftTracker speed_tracker_;
    // İlk Z "aday" olur; tam tur sonra doğru sayımla ikinci Z gelince açı bilinir
    bool has_reference_{false};
    bool is_angle_known_{false};
    std::uint32_t last_event_count_{0};
    std::int32_t reference_count_{0};
    std::int32_t index_error_counts_{0};
};

} // namespace pendulum::firmware

// ==== ControlCore ====

namespace pendulum::firmware {

struct ControlCoreConfig {
    std::int32_t cart_counts_per_revolution;
    std::int32_t cart_direction_sign;
    std::int32_t pendulum_counts_per_revolution;
    std::int32_t pendulum_direction_sign;
    float pendulum_index_angle_radians;
    SafetyLimits safety_limits;
    SupervisorLimits supervisor_limits;
};

// Bir kontrol adımının tüm girdileri; donanım okumaları döngü tarafından doldurulur
struct ControlInputs {
    std::int32_t cart_raw_count;
    std::int32_t pendulum_raw_count;
    IndexReading pendulum_index;
    // Sürücüye şu an uygulanan duty (rampa sonrası)
    float applied_duty_ratio;
    OperatorCommand command;
    bool has_loop_overrun;
    bool has_sensor_failure;
    float elapsed_seconds;
};

// Bir kontrol adımının sonucu; motor yalnızca motor_enabled true iken çalıştırılır
struct ControlOutputs {
    bool motor_enabled;
    float target_duty_ratio;
    // Operatörün seçtiği hız seviyesi (manuel profilde)
    float speed_setting_ratio;
    ControlMode mode;
    ControlFault fault;
    SafetyFault safety_fault;
    StartRejection start_rejection;
    PlantState plant_state;
    bool is_pendulum_angle_known;
    std::int32_t index_error_counts;
};

// Ölçüm, güvenlik, denetçi ve denetleyiciyi birleştiren saf mantık; donanım bilmez
class ControlCore final {
public:
    ControlCore(const ControlCoreConfig& config, IController& controller);

    [[nodiscard]] ControlOutputs step(const ControlInputs& inputs);

private:
    ShaftTracker cart_tracker_;
    PendulumAngleTracker pendulum_tracker_;
    SafetyMonitor safety_monitor_;
    ControlSupervisor supervisor_;
    IController& controller_;
};

} // namespace pendulum::firmware

// ==== StateSample: state stream mesajı ====

// State Controller'ın her kontrol adımında yayınladığı "state stream" mesajı.
// Motor Controller ve Communication Controller yalnızca bu mesajı görür; donanım bilmez.
namespace pendulum::firmware {

// Komutun nereden geldiği; ack yalnızca bu kaynağa geri gönderilir
enum class CommandSource : std::uint8_t {
    Pc,
    Mobile,
    BenchConsole,
};

// Kontrol döngüsüne giden tek komut
struct CommandRequest {
    OperatorCommand command;
    // Protokol satırındaki id; ack bu id ile döner
    std::uint32_t id;
    bool wants_ack;
    CommandSource source;
};

// Bir kontrol adımında işlenen komut ve sonucu; ack bundan üretilir
struct HandledCommand {
    CommandRequest request;
    StartRejection start_rejection;
    // Komut işlendikten sonraki mod
    ControlMode mode_after;
};

// Bir encoder'ın teşhis bilgisi: ham sayım ve pinlerde görülen hareket
struct EncoderDiagnostics {
    std::int32_t raw_count;
    // bit0 = A, bit1 = B, bit2 = Z anlık seviyesi
    std::uint8_t pin_levels;
    // Kontrol frekansında örneklemede A, B, Z pinlerinde görülen seviye değişimi sayısı
    std::uint32_t pin_toggle_counts[3];
    std::uint32_t index_event_count;
};

struct StateSample {
    // Her yayında bir artar; tüketici atlanan örnekleri buradan görür
    std::uint32_t sequence;
    std::int64_t timestamp_microseconds;
    // Durum vektörü, mod, hata ve motora verilecek komut (motor_enabled, target_duty_ratio)
    ControlOutputs outputs;
    // Bu adımda bir komut işlendiyse true
    bool has_handled_command;
    HandledCommand handled_command;
    // Son Start komutunun sonucu; kabul edildiyse None
    StartRejection last_start_rejection;
    std::uint32_t overrun_count;
    EncoderDiagnostics cart_encoder;
    EncoderDiagnostics pendulum_encoder;
    // Motor Controller'ın bir önceki adımda sürücüye gerçekten uyguladığı durum (rampa sonrası)
    float applied_duty_ratio;
    bool is_motor_enabled;
};

} // namespace pendulum::firmware

// ======================================================================
// Aşağısı yalnızca ESP-IDF derlemesinde vardır (FreeRTOS, sürücüler, Wi-Fi).
// Bilgisayardaki birim testleri (pio test -e native) yalnızca yukarıdaki saf mantığı görür.
// ======================================================================
#if defined(ESP_PLATFORM)

#include <atomic>
#include <cstddef>
#include <optional>

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "motor.h"

// ==== QuadratureEncoder (PCNT) ====

namespace pendulum::firmware {

struct QuadratureEncoderPins {
    gpio_num_t channel_a;
    gpio_num_t channel_b;
    // Z (indeks) pini; encoder'da yoksa GPIO_NUM_NC verilir
    gpio_num_t index;
};

// A/B kanallarını PCNT donanımıyla 4 kenar sayımıyla okur; ham sayımı verir
class QuadratureEncoder final {
public:
    explicit QuadratureEncoder(const QuadratureEncoderPins& pins);
    ~QuadratureEncoder();

    QuadratureEncoder(const QuadratureEncoder&) = delete;
    QuadratureEncoder& operator=(const QuadratureEncoder&) = delete;
    QuadratureEncoder(QuadratureEncoder&&) = delete;
    QuadratureEncoder& operator=(QuadratureEncoder&&) = delete;

    // Okuma başarısız olursa değer döndürmez
    [[nodiscard]] std::optional<std::int32_t> count() const;

    // Teşhis için A, B ve Z pinlerinin anlık seviyesi (bit0=A, bit1=B, bit2=Z)
    [[nodiscard]] std::uint8_t pin_levels() const;

    // Z darbesi geldikçe artar; sıfır "hiç gelmedi" demektir
    [[nodiscard]] std::uint32_t index_event_count() const;
    // Son Z darbesi anındaki sayım
    [[nodiscard]] std::int32_t index_count() const;

private:
    static void index_interrupt_handler(void* argument);

    QuadratureEncoderPins pins_;
    gpio_num_t index_pin_;
    pcnt_unit_handle_t unit_{nullptr};
    pcnt_channel_handle_t channel_a_{nullptr};
    pcnt_channel_handle_t channel_b_{nullptr};
    std::atomic<std::uint32_t> index_event_count_{0};
    std::atomic<std::int32_t> index_count_{0};
};

} // namespace pendulum::firmware

// ==== StateStream ====

namespace pendulum::firmware {

// State Controller'dan abonelere giden "state stream".
// Her abonenin kendi kuyruğu vardır; yayın hiçbir zaman beklemez, yavaş abone kontrol döngüsünü yavaşlatamaz.
class StateStream final {
public:
    StateStream() = default;
    ~StateStream();

    StateStream(const StateStream&) = delete;
    StateStream& operator=(const StateStream&) = delete;
    StateStream(StateStream&&) = delete;
    StateStream& operator=(StateStream&&) = delete;

    // Görevler başlamadan önce çağrılmalıdır (abone listesi kilitsizdir).
    // length == 1: posta kutusu, her zaman en son örnek kalır (motor için).
    // length > 1: kuyruk dolarsa en eski örnek atılır (iletişim için).
    // Kuyruk açılamazsa nullptr döner.
    [[nodiscard]] QueueHandle_t subscribe(UBaseType_t length);

    void publish(const StateSample& sample);

private:
    static constexpr std::size_t kMaxSubscribers{4};

    std::array<QueueHandle_t, kMaxSubscribers> queues_{};
    std::array<bool, kMaxSubscribers> is_mailbox_{};
    std::size_t subscriber_count_{0};
};

} // namespace pendulum::firmware

// ==== StateController ====

namespace pendulum::firmware {

// State Controller: sabit periyotta encoder'ları okur, ControlCore'u (ölçüm, güvenlik, mod, LQR/jog) çalıştırır
// ve sonucu state stream'e yayınlar. Motoru doğrudan sürmez; motor komutu da örneğin içindedir.
// Komutlar (PC, mobil, terminal) yalnızca komut kuyruğundan gelir.
class StateController final {
public:
    StateController(const QuadratureEncoder& cart_encoder, const QuadratureEncoder& pendulum_encoder,
                    ControlCore& control_core, const MotorController& motor_feedback, StateStream& state_stream);
    ~StateController();

    StateController(const StateController&) = delete;
    StateController& operator=(const StateController&) = delete;
    StateController(StateController&&) = delete;
    StateController& operator=(StateController&&) = delete;

    void start();

    // Herhangi bir görevden çağrılabilir; kuyruk doluysa komut atılır ve false döner
    [[nodiscard]] bool post_command(const CommandRequest& request);

private:
    static void task_entry(void* argument);
    void run();
    void run_one_step();
    EncoderDiagnostics make_diagnostics(const QuadratureEncoder& encoder, std::int32_t raw_count,
                                        std::uint8_t& previous_pin_levels, std::uint32_t (&toggle_counts)[3]) const;

    const QuadratureEncoder& cart_encoder_;
    const QuadratureEncoder& pendulum_encoder_;
    ControlCore& control_core_;
    const MotorController& motor_feedback_;
    StateStream& state_stream_;

    QueueHandle_t command_queue_{nullptr};
    TaskHandle_t task_handle_{nullptr};

    std::uint32_t sequence_{0};
    std::uint32_t overrun_count_{0};
    StartRejection last_start_rejection_{StartRejection::None};
    std::int64_t last_step_microseconds_{0};
    std::int32_t last_cart_count_{0};
    std::int32_t last_pendulum_count_{0};

    std::uint8_t previous_cart_pin_levels_{0};
    std::uint32_t cart_pin_toggle_counts_[3]{};
    std::uint8_t previous_pendulum_pin_levels_{0};
    std::uint32_t pendulum_pin_toggle_counts_[3]{};
};

} // namespace pendulum::firmware

#endif // ESP_PLATFORM

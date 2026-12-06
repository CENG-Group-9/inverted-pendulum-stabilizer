#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "control_core.h"

// PC ve mobil ile ortak metin protokolü; donanım bilmez, yerelde test edilir.
//
// Cihazdan giden satırlar:
//   <x_m>,<v_mps>,<angle_rad>,<omega_radps>    telemetri (50 Hz)
//   mode,<idle|stabilize|drive|fault>          mod (değişince ve 0,5 sn'de bir)
//   fault,<ad>                                 hata adı (hata varken moddan hemen sonra)
//   ack,<id>,1 | ack,<id>,0,<neden>            id'li komutun sonucu
//
// Cihaza gelen satırlar:
//   heartbeat                                  operatör bağlı
//   swing_up,<id> | hold_upright,<id>          başlat
//   idle,<id>                                  çalışıyorsa durdur, hatadaysa hatayı temizle
//   emergency_stop,<id>                        durdur
//   drive,<id>,<m/s>                           manuel sürüş yönü (işaret kullanılır)
//   set_target,<id>,<m>                        henüz desteklenmiyor, reddedilir
//   C,<n>                                      PC GUI denetleyici seçimi; derleme profili sabit olduğu için yok sayılır
//   start | stop | clear | status | help       terminalden elle kullanım
namespace pendulum::firmware::protocol {

inline constexpr std::size_t kMaxLineLength{128};

enum class WireCommandKind {
    Unknown,
    Heartbeat,
    SwingUp,
    HoldUpright,
    Idle,
    EmergencyStop,
    Drive,
    SetTarget,
    SelectController,
    Start,
    Stop,
    ClearFault,
    Status,
    Help,
};

struct WireCommand {
    WireCommandKind kind;
    bool has_id;
    std::uint32_t id;
    // drive için m/s, set_target için m, C için seçilen numara
    float value;
};

// Tek satırı çözer; bozuk satır Unknown döner, asla istisna atmaz
[[nodiscard]] WireCommand parse_command_line(std::string_view line);

enum class ImmediateAck {
    // Ack, komut kontrol döngüsünde işlendikten sonra state stream'den üretilir
    None,
    Accept,
    Reject,
};

// Bir protokol komutunun kontrol döngüsüne nasıl iletileceği
struct CommandPlan {
    // Sırayla gönderilecek komutlar; ack yalnızca sonuncusuna bağlanır
    OperatorCommand commands[2];
    std::size_t command_count;
    // Komut kontrol döngüsüne gitmeden cevaplanıyorsa
    ImmediateAck immediate_ack;
    const char* reject_reason;
};

// current_mode: son state örneğindeki mod
[[nodiscard]] CommandPlan plan_command(const WireCommand& command, ControlMode current_mode);

struct AckResult {
    bool is_accepted;
    // Kabul edildiyse nullptr
    const char* reason;
};

// Kontrol döngüsünün işlediği komuttan ack sonucu üretir
[[nodiscard]] AckResult evaluate_ack(const HandledCommand& handled_command);

[[nodiscard]] const char* wire_mode_name(ControlMode mode, bool is_balance_profile);
[[nodiscard]] const char* wire_fault_name(ControlFault fault, SafetyFault safety_fault);
[[nodiscard]] const char* wire_start_rejection_name(StartRejection rejection);

// Satırları buffer'a yazar ve yazılan bayt sayısını döndürür (sonda '\n' var, '\0' sayılmaz).
// Sığmazsa 0 döner ve buffer boş string olur.
std::size_t format_telemetry_line(const PlantState& state, float pulley_radius_meters, char* buffer,
                                  std::size_t buffer_size);
std::size_t format_ack_line(std::uint32_t id, const AckResult& result, char* buffer, std::size_t buffer_size);
std::size_t format_mode_line(ControlMode mode, bool is_balance_profile, char* buffer, std::size_t buffer_size);
std::size_t format_fault_line(ControlFault fault, SafetyFault safety_fault, char* buffer, std::size_t buffer_size);

} // namespace pendulum::firmware::protocol

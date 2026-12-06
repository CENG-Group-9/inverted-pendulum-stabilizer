#pragma once

#include <cstdint>

#include "control_core.h"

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

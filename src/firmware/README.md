# Firmware

ESP32-S3 (WROOM-1 N16R8, DevKitC-1) üzerinde çalışır. Kontrol döngüsü (200 Hz) sadece kartta döner; PC ve mobil buna sadece komut yollar, durum okur.

Pinler: `src/pin_config.h` · ayarlar: `src/control_config.h` · bağlantı şeması: `docs/wiring_diagram.pdf`

## Yapı: üç ana parça

```
                 ┌──────────────────┐
                 │ State Controller │  çekirdek 1, 200 Hz
                 └────────┬─────────┘
          state stream    │    state stream
          (posta kutusu)  │    (16'lık kuyruk)
        ┌─────────────────┴──────────────────┐
        ▼                                    ▼
┌──────────────────┐            ┌──────────────────────────┐
│ Motor Controller │            │ Communication Controller │  çekirdek 0, 50 Hz
└──────────────────┘            └──────┬─────────────┬─────┘
   çekirdek 1, BTS7960                 ▼             ▼
                                PC (USB seri)   mobil (Wi-Fi + WebSocket)
```

| Parça | Dosyalar | Görevi |
|---|---|---|
| State Controller | `state/state_controller.*` (encoder okuma, state stream, görev), `state/control_core.*` (kontrol adımı + `StateSample`), `state/state_estimation.*` (araba ve sarkaç tracker'ları), `state/safety.*` (`SafetyMonitor`, `ControlSupervisor`), `state/controllers.*` (LQR / jog / sweep) | Encoder'ları okur, durumu hesaplar, güvenlik ve mod kararını verir, denetleyiciyle motor komutunu üretir, hepsini tek bir `StateSample` olarak yayınlar. Motoru doğrudan sürmez. |
| state stream | `state/state_controller.*` içinde `StateStream` | Her abonenin kendi FreeRTOS kuyruğu var; yayın hiç beklemez, yavaş abone kontrol döngüsünü yavaşlatamaz. |
| Motor Controller | `motor/motor_controller.*` (BTS7960 sürücüsü + görev), `motor/motor_control.*` (`DutyLimiter`, `MotorCommandGate`) | Örnekteki `motor_enabled` / `target_duty_ratio` değerini rampayla BTS7960'a uygular. 15 ms (3 periyot) örnek gelmezse motoru kendisi kapatır. Uyguladığı duty'yi State Controller'a geri bildirir. |
| Communication Controller | `communication/communication_controller.*` (PC ve mobil bağlantıları + görev), `communication/wire_protocol.*`, `communication/operator_console.*` (bench konsolu) | Telemetriyi iki tarafa yayınlar, komutları çözüp State Controller'ın kuyruğuna koyar, ack'i komut gerçekten işlendikten sonra state stream'den üretir. |

`main.cpp` nesneleri kurar ve görevleri başlatır; durum LED'i de oradadır. Pin, ayar ve donanım sabitleri `src/` kökündedir.

Her `.h`/`.cpp` çifti birbiriyle ilgili birkaç sınıfı `// ==== Sınıf ====` başlıklarıyla ayrılmış bölümlerde tutar. Donanıma dokunan kod (`state_controller`, `motor_controller`, `communication_controller`, `operator_console`) ile saf mantık ayrı dosyalardadır; saf mantık bilgisayarda derlenip test edilir.

Donanımdan bağımsız mantık (`state_estimation`, `safety`, `controllers`, `control_core`, `motor_control`, `wire_protocol`) bilgisayarda test edilir: `pio test -e native`.

## Bağlantılar

**PC:** DevKitC-1'in "UART" yazan USB-C portu (UART0, 115200). ESP_LOG satırları da aynı porttan çıkar; harfle başladıkları için telemetri ayrıştırıcıları onları yok sayar.

**Mobil:** kart `pendulum-g9` adında Wi-Fi ağı açar (şifre `control_config.h` içinde). Uygulama `ws://192.168.4.1:80/ws` adresine bağlanır. Aynı anda tek istemci; son bağlanan kazanır.

`control_config.h` içindeki `kPcLinkMode = PcLinkMode::BenchConsole` seçilirse USB seri protokol yerine eski renkli terminal çalışır (ok tuşlarıyla sürüş, ayrıntılı encoder teşhisi). İkisi aynı girişi okuduğu için aynı anda olamaz.

## Protokol

Satır tabanlı metin, iki bağlantıda da aynı. Her satır `\n` ile biter.

**Cihazdan giden**

| Satır | Ne zaman |
|---|---|
| `<x_m>,<v_mps>,<angle_rad>,<omega_radps>` | 50 Hz |
| `mode,<idle\|stabilize\|drive\|fault>` | mod değişince ve 0,5 sn'de bir |
| `fault,<ad>` | hata varken `mode,fault` satırından hemen sonra |
| `ack,<id>,1` / `ack,<id>,0,<neden>` | id'li komut işlendiğinde |
| `# ...` | `status`, `help` ve bilinmeyen komut cevapları (sadece PC) |

- `x`: araba konumu, m; başlangıç ya da son hata temizleme noktası 0. Mil açısından `x = mil_radyanı × 0,003175` ile çevrilir (makara yarıçapı `hardware_constants.h`, doğrulanmalı).
- `angle`: 0 = dik yukarı. Sarkaç Z kalibrasyonu yapılana kadar açı mutlak değildir.
- Hata adları: `pendulum_fell`, `loop_overrun`, `sensor_failure`, `position_limit`, `overspeed`, `stall`, `command_timeout`, `encoder_count_loss`, `invalid_measurement`.
- Ret nedenleri: `sensors_not_calibrated`, `angle_unknown`, `outside_start_window`, `faulted`, `fault_active`, `not_running`, `queue_full`, `unsupported`.

**Cihaza gelen**

| Satır | Ne yapar |
|---|---|
| `heartbeat` | Operatör bağlı (mobil 200 ms'de bir yollar) |
| `swing_up,<id>`, `hold_upright,<id>`, `start` | Başlat |
| `idle,<id>` | Çalışıyorsa durdur, hatadaysa hatayı temizle (araba ortada olmalı) |
| `emergency_stop,<id>`, `stop` | Durdur |
| `clear` | Hatayı temizle |
| `drive,<id>,<m/s>` | Manuel sürüş: işarete göre sağa/sola. Durmuşsa önce başlatır. Komut 0,6 sn yenilenmezse araba durur. Hız değeri henüz kullanılmıyor (jog hız seviyesi geçerli). |
| `set_target,<id>,<m>` | Henüz yok: `ack,<id>,0,unsupported` |
| `C,<n>` | PC GUI denetleyici seçimi: yok sayılır, denetleyici `kOperatingProfile` ile derlemede seçilir |
| `status`, `help` | Terminal için insan okur tek satır |

Operatörden 10 saniye komut ya da heartbeat gelmezse motor kesilir.

## Güvenlik katmanları

1. `SafetyMonitor`: konum, hız, sıkışma, Z sayım kaybı, operatör zaman aşımı.
2. `ControlSupervisor`: motor yalnızca `Running` modunda; hata ancak operatör onayıyla temizlenir.
3. Motor Controller: state stream 15 ms susarsa motor kapanır.
4. Görev watchdog'u: State veya Motor Controller 1 sn takılırsa kart yeniden başlar; sürücü kapalı açılır.

## İlk derleme notu

`sdkconfig.defaults` değişti (WebSocket desteği, ağ yığını çekirdek 0'da). Daha önce derlediysen yereldeki `sdkconfig.esp32-s3-devkitc-1` dosyasını sil, yoksa yeni ayarlar uygulanmaz.

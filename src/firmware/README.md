# Firmware

ESP32-S3 (WROOM-1 N16R8) üzerinde çalışır. Kontrol döngüsü (200 Hz) sadece kartta döner; PC ve mobil buna sadece komut yollar, durum okur.

Pinler: `src/config/pin_config.h`

## Klasör yapısı

```
src/
  main.cpp       giriş noktası: nesneleri kurar, görevleri başlatır
  config/        pinler, donanım sabitleri, ayarlanabilir değerler ve güvenlik sınırları
  core/          donanımsız kontrol mantığı: ölçüm, güvenlik, denetçi, ControlCore
  controllers/   IController uygulamaları: LQR, motor testi, manuel sürüş
  drivers/       ESP32 donanımı: motor sürücü, encoder (PCNT), durum LED'i
  app/           FreeRTOS görevleri: kontrol döngüsü, operatör konsolu
test/            core/ ve controllers/ için birim testleri (pio test -e native)
docs/            bağlantı şeması, donanım özeti, datasheet'ler
```

`core/` ve `controllers/` ESP-IDF'e bağlı değildir, bu yüzden bilgisayarda test edilir. Donanıma dokunan kod `drivers/` ve `app/` içinde kalır.

## Girdiler

**Donanımdan**
- Sarkaç encoder'ı (A, B, Z): sarkaç açısı ve hızı
- Araba encoder'ı (A, B): araba konumu ve hızı
- Limit switch'ler: henüz bağlı değil
- Akım ölçme (BTS7960 R_IS / L_IS): henüz bağlı değil

**Seri porttan (UART0, 115200)**

Şu an çalışanlar:

| Tuş | Ne yapar |
|---|---|
| `a` | Başlat |
| `s`, `x`, boşluk | Durdur |
| `r` | Hatayı temizle (araba ortada olmalı) |
| `h` | Heartbeat |
| `→` `←` | Bas ve tut: o yöne git, bırak: dur |
| `↑` `↓` | Hız artır / azalt |
| `?` | Yardım |

Planlananlar (henüz kodda yok):

| Komut | Ne yapar |
|---|---|
| `T<metre>` | Hedef konumu ayarlar |
| `C<0\|1>` | Denetleyici yöntemini seçer |

Operatörden 10 saniye komut ya da heartbeat gelmezse motor kesilir.

## Çıktılar

**Donanıma**
- Motor sürücüsüne PWM (20 kHz) ve enable
- Durum LED'i (yanıp söner, firmware çalışıyor demek)

**Seri porta**

Şu an: sade durum satırları (mod, hata, araba, sarkaç). Her satır sayım, konum ya da açı ve hızı gösterir.

Planlanan: 50 Hz, tek satır, herkese aynı telemetri:

```
x,x_dot,theta,theta_dot,target,method[,state]
```

| # | Alan | Birim | Not |
|---|---|---|---|
| 1 | x | m | 0 = ray ortası, + = sağ |
| 2 | x_dot | m/s | |
| 3 | theta | rad | 0 = dik, (-π, π] |
| 4 | theta_dot | rad/s | |
| 5 | target | m | `T` komutunun onayı |
| 6 | method | 0 / 1 | `C` komutunun onayı (0 = LQR, 1 = RL, kesinleşecek) |
| 7 | state | 0–3 | boşta / savuruyor / dengede / arıza (savurma henüz yok) |

Araba konumu içeride mil radyanıdır; metreye sadece bu çıkışta çevrilir: `x = mil_radyanı × 0,003175` (makara yarıçapı 3,175 mm).

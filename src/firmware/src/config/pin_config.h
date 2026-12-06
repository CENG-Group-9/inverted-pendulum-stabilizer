#pragma once // dosyayı derleme sırasında birden fazla kez eklenmesini önler

#include <array>
#include <cstddef>

#include "driver/gpio.h"

// GPIO atamaları sadece burada tanımlanır (ESP32-S3-WROOM-1 N16R8)
namespace pendulum::firmware::pins {

// Motor sürücü (BTS7960) çıkışları
inline constexpr gpio_num_t kMotorDriverForwardDrivePin{GPIO_NUM_11};
inline constexpr gpio_num_t kMotorDriverReverseDrivePin{GPIO_NUM_12};
// R_EN ileri (RPWM), L_EN geri (LPWM) yarım köprüsünü açar
inline constexpr gpio_num_t kMotorDriverForwardEnablePin{GPIO_NUM_13};
inline constexpr gpio_num_t kMotorDriverReverseEnablePin{GPIO_NUM_10};

// Sarkaç encoder'ı (Omron E6B2-CWZ6C)
inline constexpr gpio_num_t kPendulumEncoderChannelAPin{GPIO_NUM_4};
inline constexpr gpio_num_t kPendulumEncoderChannelBPin{GPIO_NUM_5};
// Z (indeks) darbesi milin her turunda bir kez gelir
inline constexpr gpio_num_t kPendulumEncoderIndexPin{GPIO_NUM_16};

// Araba encoder'ı (JGB37-520)
inline constexpr gpio_num_t kCartEncoderChannelAPin{GPIO_NUM_6};
inline constexpr gpio_num_t kCartEncoderChannelBPin{GPIO_NUM_7};

// Limit switch'ler henüz elde yok, pinler sadece ayrıldı
inline constexpr gpio_num_t kLimitSwitchLeftPin{GPIO_NUM_14};
inline constexpr gpio_num_t kLimitSwitchRightPin{GPIO_NUM_15};

// Akım ölçme (BTS7960 R_IS ve L_IS), şimdilik bağlanmayacak; GPIO1/2 ADC1 kanallarındadır
inline constexpr gpio_num_t kMotorDriverForwardCurrentSensePin{GPIO_NUM_1};
inline constexpr gpio_num_t kMotorDriverReverseCurrentSensePin{GPIO_NUM_2};

// Kart üzerindeki RGB LED WS2812'dir (GPIO48), düz GPIO ile yanmaz; harici LED + direnç bağlanır
inline constexpr gpio_num_t kStatusLedPin{GPIO_NUM_21};

inline constexpr std::array kAllPins{
    kMotorDriverForwardDrivePin,
    kMotorDriverReverseDrivePin,
    kMotorDriverForwardEnablePin,
    kMotorDriverReverseEnablePin,
    kPendulumEncoderChannelAPin,
    kPendulumEncoderChannelBPin,
    kPendulumEncoderIndexPin,
    kCartEncoderChannelAPin,
    kCartEncoderChannelBPin,
    kLimitSwitchLeftPin,
    kLimitSwitchRightPin,
    kMotorDriverForwardCurrentSensePin,
    kMotorDriverReverseCurrentSensePin,
    kStatusLedPin,
};

// Çip içi SPI flash ve PSRAM hattı (26-32) ile octal PSRAM hattı (33-37); N16R8 modülünde dışarı açılmaz
inline constexpr int kFirstFlashPsramPinNumber{26};
inline constexpr int kLastOctalPsramPinNumber{37};

// Strapping (0, 3, 45, 46), USB (19, 20) ve konsol UART0 (43, 44) pinleri de kullanılmaz
[[nodiscard]] constexpr bool is_reserved_pin(gpio_num_t pin) {
    const int pin_number{static_cast<int>(pin)};
    if (pin_number >= kFirstFlashPsramPinNumber && pin_number <= kLastOctalPsramPinNumber) {
        return true;
    }
    switch (pin) {
    case GPIO_NUM_0:
    case GPIO_NUM_3:
    case GPIO_NUM_19:
    case GPIO_NUM_20:
    case GPIO_NUM_43:
    case GPIO_NUM_44:
    case GPIO_NUM_45:
    case GPIO_NUM_46:
        return true;
    default:
        return false;
    }
}

[[nodiscard]] constexpr bool is_any_pin_reserved() {
    for (const gpio_num_t pin : kAllPins) {
        if (is_reserved_pin(pin)) {
            return true;
        }
    }
    return false;
}

[[nodiscard]] constexpr bool has_duplicate_pin() {
    for (std::size_t first_index{0}; first_index < kAllPins.size(); ++first_index) {
        for (std::size_t second_index{first_index + 1}; second_index < kAllPins.size();
             ++second_index) {
            if (kAllPins[first_index] == kAllPins[second_index]) {
                return true;
            }
        }
    }
    return false;
}

static_assert(!is_any_pin_reserved(), "A planned pin collides with a strapping, USB, console, flash or PSRAM pin");
static_assert(!has_duplicate_pin(), "Two signals are assigned to the same pin");

} // namespace pendulum::firmware::pins


// [[nodiscard]]: Genellikle hemen ardından gelen fonksiyonun dönüş değerinin göz ardı edilmemesi gerektiğini belirtir.
// constexpr: Fonksiyonun, uygun sabit girdilerle derleme zamanında hesaplanabilmesine izin verir.

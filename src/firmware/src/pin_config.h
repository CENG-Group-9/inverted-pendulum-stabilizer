#pragma once // dosyayı derleme sırasında birden fazla kez eklenmesini önler

#include <array>
#include <cstddef>

#include "driver/gpio.h"
#include "sdkconfig.h"

// GPIO atamaları sadece burada tanımlanır
namespace pendulum::firmware::pins {

#if CONFIG_IDF_TARGET_ESP32S3

// Motor sürücü (BTS7960) çıkışları
inline constexpr gpio_num_t kMotorDriverForwardDrivePin{GPIO_NUM_11};
inline constexpr gpio_num_t kMotorDriverReverseDrivePin{GPIO_NUM_12};
// R_EN ileri (RPWM), L_EN geri (LPWM) yarım köprüsünü açar
inline constexpr gpio_num_t kMotorDriverForwardEnablePin{GPIO_NUM_13};
inline constexpr gpio_num_t kMotorDriverReverseEnablePin{GPIO_NUM_10};

// Sarkaç encoder'ı (Omron E6B2-CWZ6C)
inline constexpr gpio_num_t kPendulumEncoderChannelAPin{GPIO_NUM_4};
inline constexpr gpio_num_t kPendulumEncoderChannelBPin{GPIO_NUM_5};

// Araba encoder'ı (JGB37-520)
inline constexpr gpio_num_t kCartEncoderChannelAPin{GPIO_NUM_6};
inline constexpr gpio_num_t kCartEncoderChannelBPin{GPIO_NUM_7};

// Limit switch'ler henüz elde yok, pinler sadece ayrıldı
inline constexpr gpio_num_t kLimitSwitchLeftPin{GPIO_NUM_14};
inline constexpr gpio_num_t kLimitSwitchRightPin{GPIO_NUM_15};

// Akım ölçme (BTS7960 R_IS ve L_IS), şimdilik bağlanmayacak
inline constexpr gpio_num_t kMotorDriverForwardCurrentSensePin{GPIO_NUM_1};
inline constexpr gpio_num_t kMotorDriverReverseCurrentSensePin{GPIO_NUM_2};

#elif CONFIG_IDF_TARGET_ESP32

// Classic ESP32 (ESP32-WROOM-32 DevKit, 4 MB flash) stands in until the S3 board is back.
// GPIO 6-11 belong to the flash, 34-39 are input only without pull-ups, and 14 toggles at boot,
// so the enable pins sit on 32/33.

// Motor driver (BTS7960) outputs
inline constexpr gpio_num_t kMotorDriverForwardDrivePin{GPIO_NUM_25};
inline constexpr gpio_num_t kMotorDriverReverseDrivePin{GPIO_NUM_26};
// R_EN enables the forward (RPWM) half bridge, L_EN the reverse (LPWM) one
inline constexpr gpio_num_t kMotorDriverForwardEnablePin{GPIO_NUM_32};
inline constexpr gpio_num_t kMotorDriverReverseEnablePin{GPIO_NUM_33};

// Pendulum encoder (Omron E6B2-CWZ6C)
inline constexpr gpio_num_t kPendulumEncoderChannelAPin{GPIO_NUM_18};
inline constexpr gpio_num_t kPendulumEncoderChannelBPin{GPIO_NUM_19};

// Cart encoder (JGB37-520)
inline constexpr gpio_num_t kCartEncoderChannelAPin{GPIO_NUM_21};
inline constexpr gpio_num_t kCartEncoderChannelBPin{GPIO_NUM_22};

// Limit switches, not fitted yet
inline constexpr gpio_num_t kLimitSwitchLeftPin{GPIO_NUM_4};
inline constexpr gpio_num_t kLimitSwitchRightPin{GPIO_NUM_13};

// Current sense (BTS7960 R_IS and L_IS) on ADC1, not connected yet
inline constexpr gpio_num_t kMotorDriverForwardCurrentSensePin{GPIO_NUM_34};
inline constexpr gpio_num_t kMotorDriverReverseCurrentSensePin{GPIO_NUM_35};

#else
#error "No pin map for this chip"
#endif

inline constexpr std::array kAllPins{
    kMotorDriverForwardDrivePin,
    kMotorDriverReverseDrivePin,
    kMotorDriverForwardEnablePin,
    kMotorDriverReverseEnablePin,
    kPendulumEncoderChannelAPin,
    kPendulumEncoderChannelBPin,
    kCartEncoderChannelAPin,
    kCartEncoderChannelBPin,
    kLimitSwitchLeftPin,
    kLimitSwitchRightPin,
    kMotorDriverForwardCurrentSensePin,
    kMotorDriverReverseCurrentSensePin,
};

#if CONFIG_IDF_TARGET_ESP32S3
// Strapping (0, 3, 45, 46), USB (19, 20), konsol (43, 44) ve octal PSRAM (35-37) pinleri
[[nodiscard]] constexpr bool is_reserved_pin(gpio_num_t pin) {
    switch (pin) {
    case GPIO_NUM_0:
    case GPIO_NUM_3:
    case GPIO_NUM_19:
    case GPIO_NUM_20:
    case GPIO_NUM_35:
    case GPIO_NUM_36:
    case GPIO_NUM_37:
    case GPIO_NUM_43:
    case GPIO_NUM_44:
    case GPIO_NUM_45:
    case GPIO_NUM_46:
        return true;
    default:
        return false;
    }
}
#else
// Strapping (0, 2, 5, 12, 15), console (1, 3) and flash (6-11) pins
[[nodiscard]] constexpr bool is_reserved_pin(gpio_num_t pin) {
    switch (pin) {
    case GPIO_NUM_0:
    case GPIO_NUM_1:
    case GPIO_NUM_2:
    case GPIO_NUM_3:
    case GPIO_NUM_5:
    case GPIO_NUM_6:
    case GPIO_NUM_7:
    case GPIO_NUM_8:
    case GPIO_NUM_9:
    case GPIO_NUM_10:
    case GPIO_NUM_11:
    case GPIO_NUM_12:
    case GPIO_NUM_15:
        return true;
    default:
        return false;
    }
}
#endif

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

static_assert(!is_any_pin_reserved(), "A planned pin collides with a strapping, USB, console or PSRAM pin");
static_assert(!has_duplicate_pin(), "Two signals are assigned to the same pin");

} // namespace pendulum::firmware::pins


// [[nodiscard]]: Genellikle hemen ardından gelen fonksiyonun dönüş değerinin göz ardı edilmemesi gerektiğini belirtir.
// constexpr: Fonksiyonun, uygun sabit girdilerle derleme zamanında hesaplanabilmesine izin verir.
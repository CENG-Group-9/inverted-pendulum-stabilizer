#pragma once

#include <cstdint>

// Mekanik ve encoder sabitleri sadece burada tanımlanır
namespace pendulum::firmware::hardware {

// JGB37-520 datasheet: motor milinin bir turunda her kanalda 11 darbe
inline constexpr std::int32_t kEncoderPulsesPerMotorRevolution{11};
// A ve B kanallarının her kenarı sayılır
inline constexpr std::int32_t kQuadratureEdgesPerPulse{4};
// 12 V 1000 RPM versiyonu için 10:1; motor etiketinden doğrulanmalı
inline constexpr std::int32_t kGearboxReductionRatio{10};

inline constexpr std::int32_t kCountsPerOutputRevolution{
    kEncoderPulsesPerMotorRevolution * kQuadratureEdgesPerPulse * kGearboxReductionRatio};

// Omron E6B2-CWZ6C 600 P/R; A ve B'nin 4 kenarı sayılır
inline constexpr std::int32_t kPendulumEncoderPulsesPerRevolution{600};
inline constexpr std::int32_t kPendulumCountsPerRevolution{kPendulumEncoderPulsesPerRevolution *
                                                           kQuadratureEdgesPerPulse};
// Z darbesinde sarkacın dik yukarıya göre açısı; ilk kalibrasyonda ölçülüp güncellenir
inline constexpr float kPendulumIndexAngleRadians{0.0F};
inline constexpr std::int32_t kPendulumEncoderDirectionSign{1};

// Motor milindeki makaranın yarıçapı: 1 rad mil dönüşü = bu kadar metre araba yolu.
// Donanım özetindeki değer (3,175 mm); kayış ve makara takılınca ölçülüp doğrulanmalı
inline constexpr float kPulleyRadiusMeters{0.003175F};

// +1: ileri duty sayımı artırır, -1: azaltır; ilk testte doğrulanır
inline constexpr std::int32_t kCartEncoderDirectionSign{1};

} // namespace pendulum::firmware::hardware

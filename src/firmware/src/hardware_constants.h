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

// +1: ileri duty sayımı artırır, -1: azaltır; ilk testte doğrulanır
inline constexpr std::int32_t kCartEncoderDirectionSign{1};

} // namespace pendulum::firmware::hardware

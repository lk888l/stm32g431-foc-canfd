#pragma once
#include "roller/control/cogging_map.hpp"
#include "roller/control/math.hpp"

namespace roller::control {
inline bool cogging_matches(float offset, unsigned poles, int direction) noexcept {
    return std::isfinite(offset) && poles == cogging::pole_pairs && direction == cogging::direction &&
           std::abs(wrap_signed(offset - cogging::reference_offset)) <= 0.1F;
}
inline float cogging_lookup(float raw_angle) noexcept {
    // The lookup already wraps both neighbors. Floor a bounded signed index
    // so phase advance across zero needs no division or remainder.
    const float angle = std::abs(raw_angle) < 128 * tau ? raw_angle : wrap(raw_angle);
    const float phase = static_cast<float>(cogging::direction) * angle * (1024.0F / tau);
    const auto trunc = static_cast<int>(phase);
    const auto lower = trunc - (phase < static_cast<float>(trunc));
    const auto index = static_cast<unsigned>(lower);
    const float fraction = phase - static_cast<float>(lower);
    const float a = static_cast<float>(cogging::current_100ua[index & 1023U]);
    const float b = static_cast<float>(cogging::current_100ua[(index + 1U) & 1023U]);
    return (a + fraction * (b - a)) * (0.0001F * cogging::gain);
}
inline float cogging_current(float raw_angle, float offset, unsigned poles, int direction) noexcept {
    return cogging_matches(offset, poles, direction) ? cogging_lookup(raw_angle) : 0.0F;
}
} // namespace roller::control

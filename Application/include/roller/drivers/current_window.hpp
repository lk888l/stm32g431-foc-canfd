#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
namespace roller::drivers {
// TIM1=160 MHz, ARR=4000. ADC=40 MHz, sample=24.5
// cycles, conversion=12.5. SLEW tied to AVDD: propagation <=1.05 us,
// CSA settling 1 us typical; add 0.15 us allowance. Scope validation remains needed.
// Balance the first A/B hold and the last C hold about the PWM crest,
// accounting for the 352 timer ticks needed on the leading edge.
inline constexpr std::uint32_t running_adc_trigger = 3760;
constexpr bool current_window_valid(std::uint16_t compare, unsigned rank) noexcept {
    // rank is zero-based. Both edges bound the entire sample aperture, including
    // ranks after the timer has started counting down.
    const std::uint32_t start = running_adc_trigger + rank * 148U;
    const std::uint32_t end = start + 98U;
    return compare + 352U < start && compare < 8000U - end;
}
constexpr std::array<std::uint16_t, 3> extend_low_side(std::array<std::uint16_t, 3> duty) noexcept {
    // Transfer just enough common-mode time to the low-side zero vector.
    // No line voltage changes, no duty clipping, and no new runt pulses
    // when approaching the outer edge of the modulation hexagon.
    // With center alignment, 128 counts on each side of underflow
    // give a 1.6 us pulse. Do not shorten a smaller input pulse.
    constexpr int desired = 3330, minimum = 128;
    const int high = std::max({duty[0], duty[1], duty[2]});
    if (high > desired) {
        const int low = std::min({duty[0], duty[1], duty[2]});
        const int shift = std::min(high - desired, low - minimum);
        if (shift > 0) {
            for (auto& x : duty) {
                x = static_cast<std::uint16_t>(x - shift);
            }
        }
    }
    return duty;
}
constexpr bool pwm_update_window(std::uint32_t count, bool down, bool update_pending) noexcept {
    // A TIM1 underflow ISR commits in the up-counting half. Retain a 2 us
    // guard for callers in the down-counting half and reject a pending latch.
    return count <= 4000U && (!down || count >= 320U) && !update_pending;
}
} // namespace roller::drivers

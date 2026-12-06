#pragma once
#include "roller/drivers/current_window.hpp"
#include <algorithm>
#include <array>
#include <cstdint>

namespace roller::drivers {
using AdcRanks = std::array<std::uint32_t, 7>; // ADC12 common data register, one PWM period.

constexpr std::uint16_t median3(std::uint16_t a, std::uint16_t b, std::uint16_t c) noexcept {
    return std::clamp(c, std::min(a, b), std::max(a, b));
}

struct PhaseReading {
    std::uint16_t counts;
    bool valid;
};

constexpr PhaseReading phase_reading(std::uint16_t a, std::uint16_t b, std::uint16_t c, unsigned first_rank,
                                     std::uint16_t compare) noexcept {
    const auto usable = [](std::uint16_t v) { return v > 20 && v < 4075; };
    const auto median = median3(a, b, c);
    const bool first = current_window_valid(compare, first_rank);
    const bool middle = current_window_valid(compare, first_rank + 1);
    const bool last = current_window_valid(compare, first_rank + 2);
    if (first && middle && last) {
        // At least two readings must be off the rails, including when the two
        // extremes clip at opposite rails and leave a plausible median.
        return {median, usable(a) + usable(b) + usable(c) >= 2};
    }
    if (middle && (first || last)) {
        // No majority vote is possible with two apertures. Accept an agreeing
        // pair only. 32 counts is ~0.17 A, above the nominal 35 V/L slew
        // over the 0.925 us between adjacent conversions.
        const auto other = first ? a : c;
        if (usable(b) && usable(other) && std::max(b, other) - std::min(b, other) <= 32) {
            return {static_cast<std::uint16_t>((b + other + 1U) / 2U), true};
        }
    }
    return {median, false};
}

struct AdcFrame {
    std::array<std::uint16_t, 3> current;
    std::uint16_t bus, ntc;
    std::uint8_t current_mask;
};

constexpr AdcFrame decode_adc_frame(const AdcRanks& ranks,
                                    const std::array<std::uint16_t, 3>& duty) noexcept {
    const auto low = [&ranks](unsigned i) { return static_cast<std::uint16_t>(ranks[i]); };
    const auto high = [&ranks](unsigned i) { return static_cast<std::uint16_t>(ranks[i] >> 16); };
    const auto a = phase_reading(low(0), low(1), low(2), 0, duty[0]);
    const auto b = phase_reading(high(0), high(1), high(2), 0, duty[1]);
    const auto c = phase_reading(low(3), low(4), low(5), 3, duty[2]);
    return {{a.counts, b.counts, c.counts},
            median3(high(3), high(4), high(5)),
            low(6),
            static_cast<std::uint8_t>(a.valid | (b.valid << 1) | (c.valid << 2))};
}
} // namespace roller::drivers

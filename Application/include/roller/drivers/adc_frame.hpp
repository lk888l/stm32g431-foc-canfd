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
    // Optional sub-count refinement for the current observer only. Preserve
    // the original medians for startup, calibration and raw current checks.
    std::array<int, 3> thirds{};
    float c_weight{-1};
};

struct Triplet {
    std::uint16_t median;
    int trimmed, span;
    bool valid;
};

constexpr Triplet triplet(int a, int b, int c) noexcept {
    // Sort once for the median, clipped mean, spread and rail checks. An
    // isolated rail transient can shift the trimmed mean by <= 4/3 counts.
    const int low = std::min(std::min(a, b), c);
    const int high = std::max(std::max(a, b), c);
    const int mid = a + b + c - low - high;
    const int trimmed = std::max(low - mid, -4) + std::min(high - mid, 4);
    const bool valid = mid > 20 && mid < 4075 && (low > 20 || high < 4075);
    return {static_cast<std::uint16_t>(mid), trimmed, high - low, valid};
}

constexpr AdcFrame decode_adc_frame(const AdcRanks& ranks,
                                    const std::array<std::uint16_t, 3>& duty) noexcept {
    const auto low = [&ranks](unsigned i) { return static_cast<std::uint16_t>(ranks[i]); };
    const auto high = [&ranks](unsigned i) { return static_cast<std::uint16_t>(ranks[i] >> 16); };
    const auto bus = median3(high(3), high(4), high(5));
    // A/B share the first three holds, C is acquired separately. The
    // limiting aperture is the first one on A/B and the last one on C.
    if (current_window_valid(std::max(duty[0], duty[1]), 0) && current_window_valid(duty[2], 5)) [[likely]] {
        const auto a = triplet(low(0), low(1), low(2));
        const auto b = triplet(high(0), high(1), high(2));
        const auto c = triplet(low(3), low(4), low(5));
        AdcFrame frame{{a.median, b.median, c.median},
                       bus,
                       low(6),
                       static_cast<std::uint8_t>(a.valid | (b.valid << 1) | (c.valid << 2))};
        if (frame.current_mask == 7) [[likely]] {
            frame.thirds = {a.trimmed, b.trimmed, c.trimmed};
            // Estimate relative noise powers from same-period spreads. A
            // floor of 8 counts per channel avoids excess confidence in a tie.
            const int x = low(0) + high(0), y = low(1) + high(1), z = low(2) + high(2);
            const float ab = static_cast<float>(16 + std::max({x, y, z}) - std::min({x, y, z}));
            const float single = static_cast<float>(8 + c.span);
            frame.c_weight = single * single / (ab * ab + single * single);
        }
        return frame;
    }
    const auto a = phase_reading(low(0), low(1), low(2), 0, duty[0]);
    const auto b = phase_reading(high(0), high(1), high(2), 0, duty[1]);
    const auto c = phase_reading(low(3), low(4), low(5), 3, duty[2]);
    return {{a.counts, b.counts, c.counts},
            bus,
            low(6),
            static_cast<std::uint8_t>(a.valid | (b.valid << 1) | (c.valid << 2))};
}
} // namespace roller::drivers

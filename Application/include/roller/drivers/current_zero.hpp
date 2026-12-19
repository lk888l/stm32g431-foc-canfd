#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>

namespace roller::drivers {
enum class ZeroState : std::uint8_t { collecting, complete, failed };
enum class ZeroReason : std::uint8_t { none, range, noise, mismatch, unavailable, cancelled };

// Sort the rows of a 3x3 matrix. After sorting its columns, the fifth
// order statistic is the median of the three anti-diagonal elements.
// Constant work per phase, including a burst of alternating outliers.
constexpr int zero_median9(const std::array<std::uint16_t, 8>& previous, int now) noexcept {
    const auto sorted = [](int a, int b, int c) {
        const auto low = std::min({a, b, c}), high = std::max({a, b, c});
        return std::array{low, a + b + c - low - high, high};
    };
    const auto& x = previous;
    const auto a = sorted(x[0], x[1], x[2]);
    const auto b = sorted(x[3], x[4], x[5]);
    const auto c = sorted(x[6], x[7], now);
    const int u = std::max({a[0], b[0], c[0]});
    const int v = std::min({a[2], b[2], c[2]});
    return std::clamp(sorted(a[1], b[1], c[1])[1], std::min(u, v), std::max(u, v));
}

// Startup only, with PWM disconnected and the CSA awake. A stable but floating
// input must not become a plausible zero merely by subtracting its own mean.
class CurrentZero {
  public:
    static constexpr std::uint32_t window = 1024, timeout = 20000;
    void update(const std::array<std::uint16_t, 3>& raw, bool available, float vdda = 3.3F) noexcept {
        if (state_ != ZeroState::collecting) {
            return;
        }
        if (++elapsed_ >= timeout) {
            fail(reason_ == ZeroReason::none ? ZeroReason::unavailable : reason_);
            return;
        }
        if (!available) {
            confirming_ = false;
            clear_window();
            return;
        }
        for (unsigned i = 0; i < 3; ++i) {
            phases_[i].add(raw[i], count_);
        }
        if (++count_ != window) {
            return;
        }
        reason_ = ZeroReason::none;
        span_ = 0;
        unsigned stable_span = 0;
        bool sparse = true;
        bool agrees = confirming_;
        std::uint16_t lowest = 4095, highest = 0;
        for (unsigned i = 0; i < 3; ++i) {
            const auto& phase = phases_[i];
            lowest = std::min(lowest, phase.low.front());
            highest = std::max(highest, phase.high.front());
            span_ = std::max(span_, static_cast<std::uint32_t>(phase.high.front() - phase.low.front()));
            stable_span = std::max(stable_span, static_cast<unsigned>(phase.high.back() - phase.low.back()));
            auto sum = phase.sum;
            for (unsigned tail = 0; tail < trim; ++tail) {
                sum -= phase.low[tail] + phase.high[tail];
            }
            const float mean = static_cast<float>(sum) / static_cast<float>(window - 2 * trim);
            agrees &= std::abs(mean - means_[i]) <= 2.0F;
            means_[i] = mean;
            constexpr auto centers = window - 8;
            const float robust = static_cast<float>(phase.median_sum) / static_cast<float>(centers);
            sparse &= phase.median_high - phase.median_low <= 32 && phase.impulses <= 3 * centers &&
                      std::abs(robust - mean) <= 1.5F && mean - phase.low.back() <= 64 &&
                      phase.high.back() - mean <= 64;
        }
        // DRV8316C VREF is 2.8 V..AVDD (~3.3 V), so zero is about 1.4..1.65 V.
        // Check even the discarded samples against the physical zero range.
        confirming_ = false;
        if (!std::isfinite(vdda) || lowest * vdda / 4095.0F < 1.25F || highest * vdda / 4095.0F > 1.85F) {
            reason_ = ZeroReason::range;
        } else if (*std::max_element(means_.begin(), means_.end()) -
                       *std::min_element(means_.begin(), means_.end()) >
                   80) {
            reason_ = ZeroReason::mismatch;
        } else if (stable_span > 32) {
            // Sparse spikes can spoil the trimmed span even with a stable
            // zero. Require two contiguous, independently qualified windows.
            // The operating offset is still the trimmed raw mean, never the
            // output of a filter that could mask a DC shift.
            confirming_ = sparse;
            if (!sparse || !agrees) {
                reason_ = ZeroReason::noise;
            }
        }
        if (reason_ == ZeroReason::none) {
            state_ = ZeroState::complete;
        } else if (++rejected_ >= 3) {
            fail(reason_);
        } else {
            clear_window();
        }
    }
    void fail(ZeroReason reason) noexcept {
        if (state_ == ZeroState::collecting) {
            state_ = ZeroState::failed;
            reason_ = reason;
        }
    }
    bool valid() const noexcept {
        return state_ == ZeroState::complete;
    }
    bool failed() const noexcept {
        return state_ == ZeroState::failed;
    }
    ZeroState state() const noexcept {
        return state_;
    }
    ZeroReason reason() const noexcept {
        return reason_;
    }
    const std::array<float, 3>& means() const noexcept {
        return means_;
    }
    std::uint32_t span() const noexcept {
        return span_;
    }
    std::uint32_t elapsed() const noexcept {
        return elapsed_;
    }

  private:
    // Keep the five extrema at either end. A 32-count trimmed span qualifies
    // immediately. For wider spans also bound every temporal median of nine,
    // the average absolute difference from the unfiltered middle sample and
    // the bias of the trimmed mean relative to the median series.
    static constexpr unsigned trim = 4;
    struct PhaseWindow {
        std::array<std::uint16_t, trim + 1> low{}, high{};
        std::uint32_t sum{};
        std::array<std::uint16_t, 8> history{};
        std::uint16_t median_low{4095}, median_high{};
        std::uint32_t impulses{}, median_sum{};
        PhaseWindow() noexcept {
            low.fill(4095);
        }
        static void keep(std::array<std::uint16_t, trim + 1>& tail, std::uint16_t value,
                         auto before) noexcept {
            if (!before(value, tail.back())) {
                return;
            }
            unsigned i = trim;
            while (i && before(value, tail[i - 1])) {
                tail[i] = tail[i - 1];
                --i;
            }
            tail[i] = value;
        }
        void add(std::uint16_t value, unsigned index) noexcept {
            if (index >= history.size()) {
                const auto median = static_cast<std::uint16_t>(zero_median9(history, value));
                median_low = std::min(median_low, median);
                median_high = std::max(median_high, median);
                median_sum += median;
                impulses += static_cast<unsigned>(std::abs(history[4] - median));
            }
            for (unsigned i = 1; i < history.size(); ++i) {
                history[i - 1] = history[i];
            }
            history.back() = value;
            sum += value;
            keep(low, value, std::less<>{});
            keep(high, value, std::greater<>{});
        }
    };
    void clear_window() noexcept {
        count_ = 0;
        phases_ = {};
    }
    ZeroState state_{};
    ZeroReason reason_{};
    bool confirming_{};
    std::uint32_t elapsed_{}, count_{}, rejected_{}, span_{};
    std::array<PhaseWindow, 3> phases_{};
    std::array<float, 3> means_{2048, 2048, 2048};
};

// Optional refinement in the existing nSLEEP wake interval. Use the actual
// running ADC aperture while PWM is still disconnected. A moving rotor,
// clipped code or inconsistent window keeps the qualified startup result.
class WakeZero {
  public:
    static constexpr unsigned window = 48;
    using Offsets = std::array<float, 3>;

    void update(const std::array<std::uint16_t, 3>& raw, const Offsets& startup, std::uint16_t encoder,
                bool available) noexcept {
        if (done_) {
            return;
        }
        if (!count_) {
            first_ = encoder;
        }
        const unsigned distance = (encoder - first_) & 0x3FFFU;
        if (!available || encoder >= 16384 || (distance > 1 && distance < 16383)) {
            done_ = true;
            return;
        }
        for (unsigned i = 0; i < 3; ++i) {
            const float error = raw[i] - startup[i];
            if (std::abs(error) > 48 || (std::abs(error) > 16 && ++outliers_ > 4)) {
                done_ = true;
                return;
            }
            correction_[i] += std::clamp(error, -10.0F, 10.0F);
        }
        if (++count_ == window) {
            done_ = true;
            const auto [low, high] = std::minmax_element(correction_.begin(), correction_.end());
            if (*low < -8.0F * window || *high > 8.0F * window || *high - *low > 5.0F * window) {
                return;
            }
            for (unsigned i = 0; i < 3; ++i) {
                correction_[i] = startup[i] + correction_[i] * (0.75F / window);
            }
            valid_ = true;
        }
    }
    const Offsets& select(const Offsets& startup) const noexcept {
        return valid_ ? correction_ : startup;
    }

  private:
    Offsets correction_{};
    unsigned count_{}, outliers_{};
    std::uint16_t first_{};
    bool done_{}, valid_{};
};
} // namespace roller::drivers

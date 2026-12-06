#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>

namespace roller::drivers {
enum class ZeroState : std::uint8_t { collecting, complete, failed };
enum class ZeroReason : std::uint8_t { none, range, noise, mismatch, unavailable, cancelled };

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
            clear_window();
            return;
        }
        for (unsigned i = 0; i < 3; ++i) {
            phases_[i].add(raw[i]);
        }
        if (++count_ != window) {
            return;
        }
        reason_ = ZeroReason::none;
        span_ = 0;
        unsigned stable_span = 0;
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
            means_[i] = static_cast<float>(sum) / static_cast<float>(window - 2 * trim);
        }
        // DRV8316C VREF is 2.8 V..AVDD (~3.3 V), so zero is about 1.4..1.65 V.
        // Check even the discarded samples against the physical zero range.
        if (lowest * vdda / 4095.0F < 1.25F || highest * vdda / 4095.0F > 1.85F) {
            reason_ = ZeroReason::range;
        } else if (stable_span > 32) {
            reason_ = ZeroReason::noise;
        } else if (*std::max_element(means_.begin(), means_.end()) -
                       *std::min_element(means_.begin(), means_.end()) >
                   80) {
            reason_ = ZeroReason::mismatch;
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
    // Keep the five extrema at either end. Four isolated conversions per tail
    // may be noisy; the other 1016 must share a 32-count band in each phase.
    static constexpr unsigned trim = 4;
    struct PhaseWindow {
        std::array<std::uint16_t, trim + 1> low{}, high{};
        std::uint32_t sum{};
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
        void add(std::uint16_t value) noexcept {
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
    std::uint32_t elapsed_{}, count_{}, rejected_{}, span_{};
    std::array<PhaseWindow, 3> phases_{};
    std::array<float, 3> means_{2048, 2048, 2048};
};
} // namespace roller::drivers

#pragma once
#include <algorithm>
#include <cstdint>

namespace roller::bench {
// Independent of the feedback filter and the encoder table. Each 1 kHz
// update closes a 10 ms interval, including while the host reads trace RAM.
struct SpeedSummary {
    std::uint32_t windows{}, slow{}, longest{}, invalid{};
    std::int32_t minimum{}, maximum{};
    std::int64_t sum{};
    std::uint64_t squares{};
};
static_assert(sizeof(SpeedSummary) == 40);

class SpeedMonitor {
  public:
    void start(int threshold) noexcept {
        summary = {};
        threshold_ = threshold;
        index_ = filled_ = run_ = 0;
    }

    void push(unsigned raw) noexcept {
        if (raw >= 16384 || summary.windows >= 360000) {
            ++summary.invalid;
            filled_ = run_ = 0;
            return;
        }
        if (filled_ == 10) {
            const int delta = static_cast<int>((raw + 8192U - codes_[index_]) & 16383U) - 8192;
            const std::int32_t step = threshold_ < 0 ? -delta : delta;
            if (!summary.windows) {
                summary.minimum = summary.maximum = step;
            }
            ++summary.windows;
            summary.sum += step;
            summary.squares += static_cast<unsigned>(step * step);
            summary.minimum = std::min(summary.minimum, step);
            summary.maximum = std::max(summary.maximum, step);
            if (threshold_ < 0 ? step < -threshold_ : step < threshold_) {
                ++summary.slow;
                summary.longest = std::max(summary.longest, ++run_);
            } else {
                run_ = 0;
            }
        } else {
            ++filled_;
        }
        codes_[index_] = static_cast<std::uint16_t>(raw);
        index_ = (index_ + 1U) % 10U;
    }

    SpeedSummary summary{};

  private:
    int threshold_{};
    unsigned index_{}, filled_{};
    std::uint32_t run_{};
    std::uint16_t codes_[10]{};
};
} // namespace roller::bench

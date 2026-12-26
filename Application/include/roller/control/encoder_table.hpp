#pragma once
#include "roller/control/math.hpp"

namespace roller::control {
// Mechanical correction to ADD in raw encoder coordinates, before the motor
// direction and pole-pair conversions. Always index cogging with the raw code.
struct EncoderTable {
    static constexpr unsigned size = 64;
    static constexpr int pitch = encoder_cpr / size;
    static constexpr float scale = 64.0F;
    std::array<std::int16_t, size> correction_q6{};
    std::uint32_t enabled{};

    float correction(std::uint16_t raw) const noexcept {
        const unsigned i = (raw / pitch) & (size - 1U);
        const float fraction = static_cast<float>(raw % pitch) * (1.0F / pitch);
        const float a = correction_q6[i], b = correction_q6[(i + 1) & (size - 1U)];
        return (a + fraction * (b - a)) * (1.0F / scale);
    }

    bool valid(unsigned poles) const noexcept {
        if (enabled > 1 || poles == 0 || poles > 32) {
            return false;
        }
        int sum = 0;
        for (unsigned i = 0; i < size; ++i) {
            const int a = correction_q6[i], b = correction_q6[(i + 1) & (size - 1U)];
            // Bound phase correction to one electrical radian and local
            // scale error to 20%. Check the wrap segment as well.
            if ((!enabled && a) ||
                static_cast<float>(std::abs(a)) * static_cast<float>(poles) > scale * encoder_cpr / tau ||
                std::abs(b - a) > pitch * 64 / 5) {
                return false;
            }
            sum += a;
        }
        return std::abs(sum) <= static_cast<int>(size) * 64; // DC belongs to the electrical offset.
    }
};

// A uniform field-angle grid gives both directions equal weight, even during
// stick-slip. Project only the low mechanical harmonics. The large 12/14/28
// per-revolution torque terms do not belong in the encoder correction.
class EncoderSweep {
  public:
    static constexpr unsigned bins = EncoderTable::size;
    static constexpr unsigned per_bin = 125;
    static constexpr unsigned points = bins * per_bin;
    static constexpr unsigned harmonics = 4;

    void begin(std::uint16_t start) noexcept {
        origin_ = static_cast<float>(start);
        count_ = 0;
        mean_ = 0;
        // SinCos{} is the identity rotation, not a zero Fourier coefficient.
        for (auto& direction : projection_) {
            for (auto& sweep : direction) {
                sweep.fill({0, 0});
            }
        }
        table_.enabled = 0;
    }

    void sample(std::uint32_t tick, std::uint32_t duration, std::int64_t movement,
                Trigonometry trig = software_sincos) noexcept {
        // Sample at the same interior grid points in both directions. An
        // invalid length must not divide by zero or index past the last bin.
        if (!trig || duration < 2 * points || duration % (2 * points) || tick == 0 ||
            tick - 1U >= 2U * duration) {
            return;
        }
        const bool reverse = tick > duration;
        const unsigned phase = reverse ? 2U * duration - tick : tick;
        const unsigned stride = duration / points; // 20 or 250 PWM periods
        if (phase % stride != stride / 2U) {
            return;
        }
        const unsigned point = phase / stride;
        auto& sum = sums_[reverse ? 1 : 0][point / per_bin];
        if (point % per_bin == (reverse ? per_bin - 1U : 0U)) {
            sum = 0;
        }
        // A slipping rotor fails the travel and residual checks. Bound even
        // rejected data before accumulating it in a signed 32-bit bin.
        const auto bounded =
            static_cast<std::int32_t>(std::clamp<std::int64_t>(movement, -2 * encoder_cpr, 2 * encoder_cpr));
        sum += bounded;
        // Use all midpoints for the projection. Averaging into 64 bins first
        // aliases the 66th mechanical order into the second. Direction is
        // unknown during the first segment, so evaluate both possible ramps.
        const float x = (static_cast<float>(point) + 0.5F) * (1.0F / points);
        const float travel = x * encoder_cpr;
        const auto base = trig(x * tau);
        auto wave = base;
        for (unsigned h = 0; h < harmonics; ++h) {
            add(projection_[0][reverse][h], wave, static_cast<float>(bounded) - travel);
            add(projection_[1][reverse][h], wave, static_cast<float>(bounded) + travel);
            wave = next(wave, base);
        }
        ++count_;
    }

    // One small job at a time during the existing 500 ms settle interval.
    // No transform, table fit or Flash access in the running current loop.
    bool fit(unsigned job, int direction, unsigned poles, Trigonometry trig) noexcept {
        const float sign = static_cast<float>(direction);
        const float pitch = static_cast<float>(EncoderTable::pitch);
        const float rad = tau / encoder_cpr;
        if (count_ != 2 * points || (direction != 1 && direction != -1) || !poles || poles > 32 || !trig ||
            job > 3 * bins + 1) {
            return false;
        }
        if (job < bins) {
            mean_ += residual(job, sign) * (1.0F / bins);
        } else if (job < 2 * bins) {
            const auto i = job - bins;
            const float average = residual(i, sign) - mean_;
            if (std::abs(average) * rad * static_cast<float>(poles) > 1.0F) {
                return false;
            }
        } else if (job == 2 * bins) {
            // Rotate the field-grid coefficients to raw sensor coordinates.
            // The reverse direction conjugates the grid before that rotation.
            const auto base = trig(wrap((origin_ + mean_) * rad));
            auto wave = base;
            const auto& projection = projection_[direction < 0];
            float energy = 0;
            for (unsigned h = 0; h < harmonics; ++h) {
                const auto f = projection[0][h], r = projection[1][h];
                common_[h] = next({sign * (f.sine + r.sine), f.cosine + r.cosine}, wave);
                const float ds = f.sine - r.sine, dc = f.cosine - r.cosine;
                energy += ds * ds + dc * dc;
                wave = next(wave, base);
            }
            const float to_electrical = rad * static_cast<float>(poles);
            if (!(0.5F * energy * to_electrical * to_electrical < 0.06F * 0.06F)) {
                return false; // Non-repeatable directional harmonics.
            }
        } else if (job <= 3 * bins) {
            const auto i = job - 2 * bins - 1;
            const float angle = static_cast<float>(i) * pitch * rad;
            // Invert raw = true + error(true) with a second lookup at the
            // estimated true angle. Avoid folding the offset into the table.
            const float first = evaluate(trig(angle));
            const float correction = -evaluate(trig(wrap(angle - first * rad)));
            if (!std::isfinite(correction) || std::abs(correction) > 500) {
                return false;
            }
            const float scaled = correction * EncoderTable::scale;
            table_.correction_q6[i] = static_cast<std::int16_t>(scaled + std::copysign(0.5F, scaled));
        } else if (job == 3 * bins + 1) {
            table_.enabled = 1;
            if (!table_.valid(poles)) {
                table_.enabled = 0;
                return false;
            }
        }
        return true;
    }

    float offset(int direction, unsigned poles) const noexcept {
        return wrap((origin_ + mean_) * (tau / encoder_cpr) * static_cast<float>(direction) *
                    static_cast<float>(poles));
    }
    const EncoderTable& table() const noexcept {
        return table_;
    }

  private:
    float residual(unsigned i, float sign) const noexcept {
        return static_cast<float>(sums_[0][i] + sums_[1][i]) * (0.5F / per_bin) -
               sign * (static_cast<float>(i) + 0.5F) * EncoderTable::pitch;
    }
    static SinCos next(SinCos a, SinCos b) noexcept {
        return {a.sine * b.cosine + a.cosine * b.sine, a.cosine * b.cosine - a.sine * b.sine};
    }
    static void add(SinCos& accumulator, SinCos wave, float value) noexcept {
        // Each direction contributes half of the two-sided coefficient.
        accumulator.sine += (1.0F / points) * value * wave.sine;
        accumulator.cosine += (1.0F / points) * value * wave.cosine;
    }
    float evaluate(SinCos base) const noexcept {
        auto wave = base;
        float sum = 0;
        for (const auto& h : common_) {
            sum += h.sine * wave.sine + h.cosine * wave.cosine;
            wave = next(wave, base);
        }
        return sum;
    }

    std::array<std::array<std::int32_t, bins>, 2> sums_{};
    using Projection = std::array<SinCos, harmonics>;
    std::array<std::array<Projection, 2>, 2> projection_{};
    Projection common_{};
    EncoderTable table_{};
    float origin_{}, mean_{};
    unsigned count_{};
};
} // namespace roller::control

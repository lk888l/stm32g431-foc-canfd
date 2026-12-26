#pragma once
#include "roller/control/cogging_map.hpp"
#include "roller/control/math.hpp"
#include <algorithm>
#include <cmath>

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

// The direction-even map is indexed by raw SSI. The smaller direction-odd
// terms depend on rotation and must vanish at rest, including at the seam.
class CoggingFeedforward {
  public:
    static constexpr float damping_gain = 1.06F;
    static constexpr float peak = [] {
        int largest = 0;
        for (int value : cogging::current_100ua) {
            largest = std::max(largest, value < 0 ? -value : value);
        }
        return static_cast<float>(largest) * (0.0001F * cogging::gain * damping_gain);
    }();

    void reset() noexcept {
        gain_ = 0;
    }

    // The 12th and 14th mechanical orders are still strong at 9 rev/s.
    // Taper at higher speed, before approaching the current-loop bandwidth.
    void schedule(float velocity, float amps_per_rev_s, float advance) noexcept {
        const bool damping = amps_per_rev_s > 0;
        const float speed = std::abs(velocity);
        gain_ = damping ? std::clamp((17.0F - speed) * 0.125F, 0.0F, 1.0F) * damping_gain
                        : std::clamp((6.0F - speed) * 0.2F, 0.0F, 1.0F);
        if constexpr (cogging::extra_lead_s != 0 || cogging::phase_lead_counts != 0 ||
                      cogging::sixth_a_per_rev_s != 0) {
            low_ = std::clamp(std::min(2.0F - 1.5F * speed, amps_per_rev_s * (1.0F / 0.65F)), 0.0F, 1.0F);
        }
        delay_ = advance + low_ * cogging::extra_lead_s;
    }

    // Evaluate at 20 kHz. The time lead accounts for delay. The bounded
    // angular lead reverses continuously over +/-0.1 rev/s.
    float current(float raw_angle, float raw_rad_s, float age, float rotor_cosine) const noexcept {
        if (gain_ == 0) {
            return 0;
        }
        const float phase = raw_angle + raw_rad_s * (age + delay_);
        if ((cogging::phase_lead_counts == 0 && cogging::sixth_a_per_rev_s == 0) || low_ == 0) {
            return gain_ * cogging_lookup(phase);
        }
        const float raw_rev_s = raw_rad_s * (1.0F / tau);
        const float lead = low_ * (cogging::phase_lead_counts * tau / encoder_cpr) *
                           std::clamp(raw_rev_s * 10.0F, -1.0F, 1.0F);
        // The sixth electrical order follows the corrected Park angle.
        // Reuse its cosine without another CORDIC operation.
        const float c3 = rotor_cosine * (4.0F * rotor_cosine * rotor_cosine - 3.0F);
        const float velocity = raw_rev_s * static_cast<float>(cogging::direction);
        const float ripple =
            (2.0F * c3 * c3 - 1.0F) * (cogging::sixth_a_per_rev_s * low_) * std::clamp(velocity, -0.6F, 0.6F);
        return std::clamp(gain_ * cogging_lookup(phase + lead) + ripple, -peak, peak);
    }

  private:
    float gain_{}, delay_{}, low_{};
};
} // namespace roller::control

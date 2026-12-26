#pragma once
#include "roller/control/motor.hpp"
#include <algorithm>
#include <array>
#include <cstdint>

namespace roller::control {
// Velocity and unknown load torque (expressed as an equivalent q current).
// Short current perturbations and sustained acceleration have different
// apparent gains on this drive. Neither changes the user-facing Nm/A scale.
class VelocityObserver {
  public:
    void reset() noexcept {
        active_ = false;
    }

    // Compensate the delay of the differentiated MT6701 signal. Compare
    // velocities at the same time by integrating the recent net current
    // backwards, instead of filtering an already delayed speed once more.
    void update(float measured, float iq, bool fresh) noexcept {
        // The predictor only models the last millisecond. Beyond that
        // horizon, discard the unknown load and hold the last encoder speed
        // instead of integrating an unobserved acceleration indefinitely.
        if (fresh) {
            missing_ = 0;
        } else if (active_ && ++missing_ >= history_.size()) {
            reset();
        }
        if (!active_) {
            if (!fresh) {
                velocity_ = measured;
                load_ = 0;
                return;
            }
            active_ = true;
            velocity_ = measured;
            load_ = 0;
            sum_ = block_sum_ = 0;
            index_ = filled_ = 0;
        }
        if (filled_ == history_.size()) {
            sum_ -= history_[index_];
        } else {
            ++filled_;
        }
        history_[index_++] = iq;
        sum_ += iq;
        block_sum_ += iq;
        if (index_ == history_.size()) {
            // Exact rebase in constant time, even after hours of motion.
            sum_ = block_sum_;
            block_sum_ = 0;
            index_ = 0;
        }
        // Bidirectional G2208 steps gave about 4200 rev/s²/A. The two
        // predictor gains bracket that response. Roll off the gain on
        // sustained net current so the 1 ms delay correction stays damped.
        const float average =
            (sum_ - static_cast<float>(filled_) * load_) * (1.0F / static_cast<float>(history_.size()));
        const float bulk = average - std::clamp(average, -0.044F, 0.044F);
        const float correction = (gain - 2600.0F) * bulk;
        velocity_ += dt * (gain * (iq - load_) - correction);
        if (fresh) {
            // The window is causal. Half the slow correction contributes
            // to the advance during a step, while it builds up in history.
            const float advance = 0.00135F * (gain * average - 0.5F * correction);
            const float innovation = measured + advance - velocity_;
            velocity_ += 3200.0F * dt * innovation;
            load_ = std::clamp(load_ - (700000.0F * dt / gain) * innovation, -motor_rated_current,
                               motor_rated_current);
        } else {
            velocity_ = std::clamp(velocity_, -100.0F, 100.0F);
        }
    }

    float velocity() const noexcept {
        return velocity_;
    }
    float load() const noexcept {
        return load_;
    }
    // Solve u = u0 + Kd*(v_ref - v - horizon*gain*(u - load)) implicitly.
    // At constant speed u == load, so the commanded DC impedance is unchanged.
    float damping(float u0, float target, float amps_per_rev_s) const noexcept {
        const float prediction = amps_per_rev_s * (0.00063F * gain);
        return (u0 + amps_per_rev_s * (target - velocity_) + prediction * load_) / (1.0F + prediction);
    }

  private:
    static constexpr float dt = 1.0F / 20000.0F;

    static constexpr float gain = 4600.0F;
    std::array<float, 20> history_{};
    std::uint8_t index_{}, filled_{}, missing_{};
    bool active_{};
    float velocity_{}, load_{}, sum_{}, block_sum_{};
};
} // namespace roller::control

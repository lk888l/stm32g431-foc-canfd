#pragma once
#include "roller/control/current_observer.hpp"

namespace roller::control {
struct CurrentApertures {
    Abc trim{};         // Bounded deviation from the phase median, in A.
    float c_weight{-1}; // Negative when the full rank triplets are unavailable.
};

// State [i_alpha, i_beta, R]. The product R*i in the RL model makes the
// prediction nonlinear. The slowly varying resistance is shared by both axes.
class CurrentEkf {
  public:
    Abc update(Abc measured, std::uint8_t mask, AlphaBeta voltage, AlphaBeta emf, float dt, SinCos rotor = {},
               const CurrentApertures& apertures = {}, bool holding = false) noexcept {
        // Trapezoidal RL discretization with constant net voltage over dt.
        const float gain = dt / (motor_inductance + 0.5F * dt * resistance_);
        const float decay = 1.0F - gain * resistance_;
        const auto correction = inverse_park(voltage_error_, rotor.sine, rotor.cosine);
        const float next_a = decay * alpha_ + gain * (voltage.alpha - emf.alpha + correction.alpha);
        const float next_b = decay * beta_ + gain * (voltage.beta - emf.beta + correction.beta);
        const bool full = mask == 7U && apertures.c_weight >= 0;
        const bool quiet = holding && full;
        constexpr float running_q = 0.015F * 0.015F;
        if (quiet) {
            // R is poorly observable at low holding currents. Freeze it and
            // use independent steady-state priors for the two current axes.
            // At 20 kHz, decay ~0.75 and 1 mA process noise give a prior
            // variance close to (1 mA)^2 / (1 - decay^2).
            p_aa_ = p_bb_ = 0.0015F * 0.0015F;
            p_ab_ = p_ar_ = p_br_ = 0;
        } else {
            // Jacobian wrt R, including the resistance dependence of gain.
            const float ar = -0.5F * gain * (alpha_ + next_a);
            const float br = -0.5F * gain * (beta_ + next_b);
            // Symmetric upper triangle of F * P * F' + Q.
            const float far = decay * p_ar_ + ar * p_rr_;
            const float fbr = decay * p_br_ + br * p_rr_;
            // One prediction from a trusted frame retains the fitted 6%
            // back-EMF uncertainty. Longer gaps use 30%.
            const float emf_gain = (full || trusted_ ? 0.06F : 0.30F) * gain;
            const float current_q =
                running_q + emf_gain * emf_gain * (emf.alpha * emf.alpha + emf.beta * emf.beta);
            p_aa_ = decay * (decay * p_aa_ + ar * p_ar_) + ar * far + current_q;
            p_ab_ = decay * (decay * p_ab_ + ar * p_br_) + br * far;
            p_bb_ = decay * (decay * p_bb_ + br * p_br_) + br * fbr + current_q;
            p_ar_ = far;
            p_br_ = fbr;
            p_rr_ += dt * 0.000025F; // ohm^2/s
        }
        alpha_ = next_a;
        beta_ = next_b;

        // Independent phase measurements, in ampere after offset and gain
        // correction. Invalid PWM windows contribute no measurement.
        constexpr float phase_variance = 0.020F * 0.020F;
        std::uint8_t large_frames = 0;
        if (mask == 7U) [[likely]] {
            // Clarke gives two orthogonal measurements with variance 2R/3.
            // This also rejects common-mode error and saves one scalar update.
            float variance = (2.0F / 3) * phase_variance;
            if (full) {
                measured.a += apertures.trim.a;
                measured.b += apertures.trim.b;
                measured.c += apertures.trim.c;
            }
            const float imbalance = measured.a + measured.b + measured.c - sum_bias_;
            // Common bias can change slightly between startup and running
            // apertures. Track only the common mode, never individual phases.
            sum_bias_ =
                std::clamp(sum_bias_ + 0.005F * std::clamp(imbalance, -0.05F, 0.05F), -0.045F, 0.045F);
            if (full) {
                // Weighted least-squares projection onto ia+ib+ic=0. Captures
                // show correlated A/B disturbances with an approximate 58:42
                // split. The C share increases with its own aperture spread.
                const float c = imbalance * apertures.c_weight;
                const float ab = imbalance - c;
                measured.a -= 0.58F * ab;
                measured.b -= 0.42F * ab;
                measured.c -= c;
            }
            const auto i = clarke(measured);
            // Persistent innovations indicate error in the applied-voltage /
            // back-EMF model. Integrate in the rotor frame so a synchronous
            // disturbance tracks through phase rotation and missing windows.
            // At 20 kHz this gain trims DC error on a several-ms timescale.
            const bool consistent = std::abs(imbalance) < 0.07F;
            trusted_ = full && consistent;
            if (consistent) [[likely]] {
                const auto residual = park({i.alpha - next_a, i.beta - next_b}, rotor.sine, rotor.cosine);
                if (quiet) {
                    // Correlated ADC bursts can pass the sum check for two
                    // consecutive periods. Require 100 us of persistence,
                    // except for a large step. Raw protection is independent.
                    const float change = residual.d * residual.d + residual.q * residual.q;
                    if (change > 0.050F * 0.050F) {
                        large_frames = static_cast<std::uint8_t>(std::min(large_frames_ + 1, 3));
                        if (large_frames == 3 || change > 0.150F * 0.150F) {
                            p_aa_ = p_bb_ = running_q;
                        }
                    }
                }
                const float trim_gain = quiet ? 0.025F : 0.12F; // V/A per complete frame
                voltage_error_.d = std::clamp(voltage_error_.d + trim_gain * residual.d, -0.8F, 0.8F);
                voltage_error_.q = std::clamp(voltage_error_.q + trim_gain * residual.q, -0.8F, 0.8F);
            } else {
                // Never learn an inverter voltage error from an inconsistent
                // sample. A real balanced current step keeps its full gain.
                // After a blackout the prior covariance may be large. Keep
                // the first inconsistent observation from receiving near
                // unit gain just because it followed a missing window.
                const float excess = imbalance * imbalance - 0.07F * 0.07F;
                variance += (0.2F + 200.0F * std::max(p_aa_, p_bb_)) * excess;
            }
            if (quiet) {
                const float k = p_aa_ / (p_aa_ + variance);
                alpha_ += k * (i.alpha - next_a);
                beta_ += k * (i.beta - next_b);
                p_aa_ = p_bb_ = k * variance;
            } else {
                correct_pair(i.alpha - next_a, i.beta - next_b, variance);
            }
        } else {
            if (trusted_) {
                // A missing phase removes the KCL cross-check. Test the
                // available phases against the same prior, before a spike
                // can contaminate the other scalar correction. Gate only
                // the first partial frame, so a sustained change is tracked.
                const float threshold =
                    0.10F * 0.10F + 9 * (phase_variance + std::max(p_aa_, p_bb_) + std::abs(p_ab_));
                const auto outlier = [threshold](float delta) { return delta * delta > threshold; };
                if ((mask & 1U) && outlier(measured.a - next_a)) {
                    mask &= 6U;
                }
                if ((mask & 2U) && outlier(measured.b + 0.5F * next_a - 0.5F * sqrt3 * next_b)) {
                    mask &= 5U;
                }
                if ((mask & 4U) && outlier(measured.c + 0.5F * next_a + 0.5F * sqrt3 * next_b)) {
                    mask &= 3U;
                }
                trusted_ = false;
            }
            if (mask & 1U) {
                apply_gain(p_aa_, p_ab_, p_ar_, phase_variance + p_aa_, measured.a - alpha_);
            }
            if (mask & 2U) {
                correct(measured.b, -0.5F, 0.5F * sqrt3, phase_variance);
            }
            if (mask & 4U) {
                correct(measured.c, -0.5F, -0.5F * sqrt3, phase_variance);
            }
        }
        large_frames_ = large_frames;
        // Limit parameter drift when the rotor is idle and R is unobservable.
        resistance_ = std::clamp(resistance_, 0.8F * motor_resistance, 1.5F * motor_resistance);
        return {alpha_, -0.5F * alpha_ + 0.5F * sqrt3 * beta_, -0.5F * alpha_ - 0.5F * sqrt3 * beta_};
    }

    AlphaBeta estimate() const noexcept {
        return {alpha_, beta_};
    }

  private:
    void correct_pair(float da, float db, float variance) noexcept {
        // H=[I2 0]. Invert the 2x2 innovation once. The top-left block
        // of the posterior is R*K, avoiding a subtractive update when
        // the predicted uncertainty dominates after a measurement gap.
        const float det = p_aa_ * p_bb_ - p_ab_ * p_ab_;
        const float inv = 1.0F / (det + variance * (p_aa_ + p_bb_ + variance));
        const float aa = (det + variance * p_aa_) * inv;
        const float ab = variance * p_ab_ * inv;
        const float bb = (det + variance * p_bb_) * inv;
        const float ra = (p_ar_ * (p_bb_ + variance) - p_br_ * p_ab_) * inv;
        const float rb = (p_br_ * (p_aa_ + variance) - p_ar_ * p_ab_) * inv;
        alpha_ += aa * da + ab * db;
        beta_ += ab * da + bb * db;
        resistance_ += ra * da + rb * db;
        p_rr_ -= ra * p_ar_ + rb * p_br_;
        p_aa_ = variance * aa;
        p_ab_ = variance * ab;
        p_bb_ = variance * bb;
        p_ar_ = variance * ra;
        p_br_ = variance * rb;
    }
    void correct(float measured, float ha, float hb, float variance) noexcept {
        // Scalar innovation with H=[ha,hb,0]. Keep only six covariance entries.
        const float a = p_aa_ * ha + p_ab_ * hb;
        const float b = p_ab_ * ha + p_bb_ * hb;
        const float r = p_ar_ * ha + p_br_ * hb;
        apply_gain(a, b, r, variance + ha * a + hb * b, measured - (ha * alpha_ + hb * beta_));
    }
    void apply_gain(float a, float b, float r, float innovation_variance, float residual) noexcept {
        const float inv_s = 1.0F / innovation_variance;
        const float ka = a * inv_s, kb = b * inv_s, kr = r * inv_s;
        alpha_ += ka * residual;
        beta_ += kb * residual;
        resistance_ += kr * residual;
        p_aa_ -= ka * a;
        p_ab_ -= ka * b;
        p_bb_ -= kb * b;
        p_ar_ -= ka * r;
        p_br_ -= kb * r;
        p_rr_ -= kr * r;
    }
    float alpha_{}, beta_{}, resistance_{motor_resistance};
    float sum_bias_{};
    bool trusted_{};
    std::uint8_t large_frames_{};
    Dq voltage_error_{}; // Bounded model correction in volts, updated on all-valid feedback.
    float p_aa_{0.04F}, p_ab_{}, p_bb_{0.04F}, p_ar_{}, p_br_{}, p_rr_{0.04F};
};
} // namespace roller::control

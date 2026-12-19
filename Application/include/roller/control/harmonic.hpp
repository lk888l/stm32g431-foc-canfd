#pragma once
#include "roller/control/math.hpp"

namespace roller::control {
// Synchronous rejection of the sixth electrical order in the rotating frame.
// Learn two quadratures on each axis. Their coefficients represent volts,
// and have no path into the commanded current or the measured feedback.
class HarmonicCompensator {
  public:
    void reset() noexcept {
        fade_ = 0;
    }

    // Speed changes slowly relative to the electrical angle. Schedule this
    // envelope at 1 kHz, off the motion, telemetry and demodulation ticks.
    void schedule(float electrical_rev_s) noexcept {
        const float speed = std::abs(electrical_rev_s);
        if (!(speed > 50 && speed < 198)) {
            reset();
            return;
        }
        if (fade_ == 0 || electrical_rev_s * direction_ < 0) {
            cosine_ = sine_ = {};
        }
        direction_ = std::copysign(1.0F, electrical_rev_s);
        fade_ = std::min(1.0F, std::min(speed - 50, 198 - speed) * (1.0F / 22));
        lead_ = (speed - 99) * direction_ * 0.012F;
    }

    Dq step(SinCos rotor, Dq error, Dq pi_voltage, float limit, bool learn, bool update) noexcept {
        if (fade_ == 0) {
            return {};
        }
        // Triple, then double the existing Park angle. No additional
        // CORDIC transaction and no accumulated oscillator phase error.
        const float x3 = rotor.cosine * (4 * rotor.cosine * rotor.cosine - 3);
        const float y3 = rotor.sine * (3 - 4 * rotor.sine * rotor.sine);
        const float x = x3 * x3 - y3 * y3;
        const float y = 2 * x3 * y3;
        if (update) {
            // 5 kHz demodulation. Rotate the update to account for the PI
            // and the two-period PWM path. Reverse rotation reverses lead.
            const float norm2 = pi_voltage.d * pi_voltage.d + pi_voltage.q * pi_voltage.q;
            const bool valid = learn && std::abs(error.d) < 0.35F && std::abs(error.q) < 0.35F &&
                               norm2 < 0.90F * limit * limit;
            const float gain = valid ? fade_ * 0.14F : 0;
            const float retain = valid ? 0.9988F : 0.98F;
            const auto integrate = [=](Dq& c, float projection) {
                const float factor = projection * gain;
                c.d = std::clamp(retain * c.d + factor * error.d, -0.55F, 0.55F);
                c.q = std::clamp(retain * c.q + factor * error.q, -0.55F, 0.55F);
            };
            integrate(cosine_, x + lead_ * y);
            integrate(sine_, y - lead_ * x);
        }
        return {fade_ * (x * cosine_.d + y * sine_.d), fade_ * (x * cosine_.q + y * sine_.q)};
    }

  private:
    Dq cosine_{}, sine_{};
    float fade_{}, lead_{}, direction_{};
};
} // namespace roller::control

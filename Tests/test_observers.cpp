#include "roller/drive/controller.hpp"
#include "roller/drivers/adc_frame.hpp"
#include "roller/drivers/current_zero.hpp"
#include <cstdio>
#include <cstdlib>

#define CHECK(x)                                                                                             \
    do {                                                                                                     \
        if (!(x)) {                                                                                          \
            std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x);                                        \
            std::exit(1);                                                                                    \
        }                                                                                                    \
    } while (false)

using namespace roller;
using namespace roller::control;

static void window_tests() {
    // Chatter at the first/last code boundary must not create alternate
    // positive and negative damping even with a nonzero correction at zero.
    AngleTracker boundary;
    for (unsigned tick = 0; tick < 500; ++tick) {
        const auto code = static_cast<std::uint16_t>(tick % 2 ? 0 : 16383);
        CHECK(boundary.update(code * (tau / encoder_cpr), drive::Controller::dt, code, 24.25F));
        if (tick > 100) {
            CHECK(std::abs(boundary.window_velocity()) < 0.001F);
        }
    }
    // Keep checking the exact time span after the circular buffer wraps,
    // including its first sample following a missing encoder frame.
    for (auto direction : {1, -1}) {
        AngleTracker tracker;
        int code = 0;
        for (unsigned tick = 0; tick < 5000; ++tick) {
            const int stride = tick % 997 == 980 ? 24 : (tick % 127 == 0 ? 3 : 1);
            code = (code + direction * 4 * stride) & (encoder_cpr - 1);
            const float angle = static_cast<float>(code) * (tau / encoder_cpr);
            CHECK(tracker.update(angle, stride * drive::Controller::dt, static_cast<std::uint16_t>(code)));
            if (tick > 0) {
                const float initial = tick <= 20 ? 0.5F / (tick * drive::Controller::dt) : 0;
                CHECK(std::abs(tracker.window_velocity() / tau -
                               direction * (80000.0F - initial) / encoder_cpr) < 0.003F);
            }
        }
    }
    for (int i = -300; i <= 300; ++i) {
        const float angle = wrap(1.234F * i);
        const float advance = 0.001F * i;
        const auto result = advance_frame(software_sincos(angle), angle, advance, software_sincos);
        CHECK(std::abs(result.sine - std::sin(angle + advance)) < 1.0e-6F);
        CHECK(std::abs(result.cosine - std::cos(angle + advance)) < 1.0e-6F);
    }
}

static float distortion(float theta) {
    return 27 * std::sin(2 * theta) + 9 * std::cos(theta) - 2 * std::sin(4 * theta);
}

static bool calibrate(EncoderSweep& sweep, int origin, int direction, unsigned duration, bool distort,
                      float disagreement = 0, bool omit = false) {
    const float offset = static_cast<float>(origin);
    sweep.begin(static_cast<std::uint16_t>(origin));
    for (unsigned tick = 1; tick <= 2 * duration; ++tick) {
        const bool reverse = tick > duration;
        const unsigned phase = reverse ? 2 * duration - tick : tick;
        const float travel = static_cast<float>(direction * encoder_cpr) * phase / duration;
        const float theta = (offset + travel) * (tau / encoder_cpr);
        const float ripple = distort ? distortion(theta) + 19 * std::cos(22 * theta) : 0;
        const float bias = (reverse ? 1 : -1) * (37.0F + disagreement * std::sin(theta));
        if (!(omit && tick == duration / EncoderSweep::points / 2)) {
            sweep.sample(tick, duration, std::lround(travel + ripple + bias));
        }
    }
    for (unsigned job = 0; job <= 3 * EncoderSweep::bins + 1; ++job) {
        if (!sweep.fit(job, direction, 11, software_sincos)) {
            return false;
        }
    }
    return true;
}

static void encoder_tests() {
    EncoderSweep sweep;
    sweep.begin(0);
    for (unsigned duration : {0U, 300U, EncoderSweep::points, 160001U}) {
        sweep.sample(1, duration, 0);
        sweep.sample(2 * duration + 1, duration, 0);
    }
    CHECK(!sweep.fit(0, 1, 11, software_sincos));
    for (auto sign : {1, -1}) {
        for (auto origin : {12, 3287, 16370}) {
            CHECK(calibrate(sweep, origin, sign, 160000, true));
            const auto& table = sweep.table();
            CHECK(table.enabled && table.valid(11));
            CHECK(std::abs(wrap_signed(sweep.offset(sign, 11) - origin * (tau / encoder_cpr) * sign * 11)) <
                  0.0003F);
            // Verify the inverse map throughout the turn, including its seam.
            for (int raw = 0; raw < encoder_cpr; ++raw) {
                const float correction = table.correction(static_cast<std::uint16_t>(raw));
                const float theta = (raw + correction) * (tau / encoder_cpr);
                CHECK(std::abs(correction + distortion(theta)) < 0.45F);
            }
        }
    }
    CHECK(calibrate(sweep, 9000, 1, 2000000, false));
    for (auto value : sweep.table().correction_q6) {
        CHECK(std::abs(value) < 3);
    }
    // A 64-bin projection would fold 66 and 132 into the fitted second
    // and fourth harmonics. Reject those torque terms in either direction.
    for (const auto sign : {1, -1}) {
        constexpr unsigned duration = 2000000;
        sweep.begin(16370);
        for (unsigned point = 0; point < 2 * EncoderSweep::points; ++point) {
            const unsigned tick = 125 + 250 * point;
            const double x = (tick > duration ? 2 * duration - tick : tick) / double(duration);
            const double theta = (16370.0 / encoder_cpr + sign * x) * 2 * std::numbers::pi;
            const double ripple = 30 * std::sin(66 * theta) + 20 * std::cos(132 * theta) +
                                  10 * std::sin(48 * theta) + 15 * std::cos(24 * theta);
            const auto value = std::lround(sign * x * encoder_cpr + ripple + (tick > duration ? 35 : -35));
            sweep.sample(tick, duration, value);
        }
        for (unsigned job = 0; job <= 3 * EncoderSweep::bins + 1; ++job) {
            CHECK(sweep.fit(job, sign, 11, software_sincos));
        }
        for (auto value : sweep.table().correction_q6) {
            CHECK(std::abs(value) < 6);
        }
    }
    CHECK(!calibrate(sweep, 100, -1, 160000, true, 35));
    CHECK(!sweep.table().enabled);
    CHECK(!calibrate(sweep, 100, 1, 160000, false, 0, true));
    CHECK(!sweep.table().enabled);

    EncoderTable invalid{};
    invalid.correction_q6[0] = 1;
    CHECK(!invalid.valid(11));
    invalid.enabled = 1;
    invalid.correction_q6.fill(65);
    CHECK(!invalid.valid(11));
    invalid.correction_q6.fill(0);
    invalid.correction_q6.back() = 3400;
    invalid.correction_q6[62] = 1000;
    invalid.correction_q6[10] = -2200;
    invalid.correction_q6[11] = -2200;
    CHECK(!invalid.valid(11)); // Invalid wrap segment only.
    drive::Controller rejected({0, motor_torque_constant, 0.8F, 7, 1, 1}, software_sincos, invalid);
    (void)rejected.step({{}, 24, 0, 25, true, true, true, true});
    CHECK(rejected.telemetry().fault == drive::Fault::configuration);
    CHECK(!rejected.encoder_table().enabled);
    drive::Command clear{};
    clear.controlword = 0x80;
    rejected.command(clear);
    for (unsigned tick = 0; tick < 20; ++tick) {
        CHECK(!rejected.step({{}, 24, 0, 25, true, true, true, true}).enable);
    }
    CHECK(rejected.telemetry().fault == drive::Fault::none);
    CHECK(rejected.telemetry().calibration == drive::Calibration::required);
    CHECK(!rejected.telemetry().config.calibrated);

    CHECK(calibrate(sweep, 500, 1, 160000, true));
    drive::Controller controller({0, motor_torque_constant, 0.8F, 7, 1, 1}, software_sincos, sweep.table());
    drive::Command command{};
    drive::Sample sample{{}, 24, 0, 25, true, true, true, true};
    for (bool on : {false, true, false, true}) {
        command.encoder_table_enabled = on;
        controller.command(command);
        for (int i = 0; i < 30; ++i) {
            CHECK(!controller.step(sample).enable);
            CHECK(controller.telemetry().velocity == 0);
            CHECK(controller.position_counts() == (on ? std::lround(sweep.table().correction(0)) : 0));
        }
    }
}

static float harmonic_rms(float speed, bool enabled) {
    // Independent winding plant in the stationary frame with the two-period
    // PWM transport delay, fundamental back EMF and mixed 5th/7th harmonics.
    constexpr float dt = drive::Controller::dt;
    const float omega = speed * tau * 7;
    const float decay = std::exp(-dt * 10.1F / 0.0015F);
    HarmonicCompensator harmonic;
    Pi d{motor_inductance * tau * current_bandwidth, motor_resistance * tau * current_bandwidth};
    auto q = d;
    AlphaBeta winding{}, active{}, queued{};
    float energy = 0;
    for (unsigned tick = 0; tick < 6000; ++tick) {
        const float angle = omega * dt * tick;
        const auto rotor = software_sincos(angle);
        const auto current = park(winding, rotor.sine, rotor.cosine);
        const Dq error{-current.d, 0.05F - current.q};
        if (tick % 20 == 11) {
            harmonic.schedule(speed * 7);
        }
        const Dq pi_voltage{d.step(error.d, dt, 13.3F), q.step(error.q, dt, 13.3F)};
        const auto u = harmonic.step(rotor, error, pi_voltage, 13.3F, tick % 31 != 0, tick % 4 == 2);
        CHECK(std::abs(u.d) <= 0.78F && std::abs(u.q) <= 0.78F);
        const Dq requested{pi_voltage.d + (enabled ? u.d : 0), pi_voltage.q + (enabled ? u.q : 0)};
        const auto voltage = limit_vector(requested, 13.3F);
        d.track(voltage.d, requested.d);
        q.track(voltage.q, requested.q);
        const auto emf = inverse_park(
            {0.29F * std::cos(6 * angle + 0.4F), speed * tau * motor_back_emf + 0.24F * std::sin(6 * angle)},
            rotor.sine, rotor.cosine);
        winding.alpha = decay * winding.alpha + ((1 - decay) / 10.1F) * (active.alpha - emf.alpha);
        winding.beta = decay * winding.beta + ((1 - decay) / 10.1F) * (active.beta - emf.beta);
        active = queued;
        const auto advance = software_sincos(angle + 2 * omega * dt);
        queued = inverse_park(voltage, advance.sine, advance.cosine);
        if (tick >= 4000) {
            energy += error.d * error.d + error.q * error.q;
        }
    }
    return std::sqrt(energy / 2000);
}

static void harmonic_tests() {
    for (float v : {10.5F, 13.0F, 16.0F, 20.0F, 24.0F}) {
        for (float speed : {v, -v}) {
            const float before = harmonic_rms(speed, false), after = harmonic_rms(speed, true);
            std::printf("Sixth harmonic at %g rev/s: %g to %g A RMS\n", speed, before, after);
            CHECK(after < 0.35F * before);
        }
    }
    HarmonicCompensator h;
    const auto step = [&](float speed, bool learn, float voltage = 0) {
        h.schedule(speed);
        return h.step({}, {0.1F, 0}, {voltage, 0}, 10, learn, true).d;
    };
    CHECK(step(40, true) == 0);
    CHECK(step(120, true, 9.9F) == 0);
    CHECK(step(120, true) > 0);
    CHECK(step(-120, false) == 0);
    CHECK(step(-120, true) > 0);
    CHECK(step(210, true) == 0);
    CHECK(step(120, false) == 0);
}

static void velocity_observer_tests() {
    VelocityObserver v;
    for (unsigned i = 0; i < 50000; ++i) {
        v.update(2, 0.05F, true);
    }
    CHECK(std::abs(v.velocity() - 2) < 0.0001F);
    CHECK(std::abs(v.load() - 0.05F) < 0.0001F);
    CHECK(std::abs(v.damping(0.05F, 2, 6.5F) - 0.05F) < 0.0001F);
    // Large, sustained loads must still be identified. Changing the
    // acceleration model must not impose a clamp on DC impedance.
    for (float load : {0.25F, -0.20F, 0.05F}) {
        for (unsigned i = 0; i < 2000; ++i) {
            v.update(2, load, true);
        }
        CHECK(std::abs(v.load() - load) < 0.0001F);
        CHECK(std::abs(v.damping(load, 2, 6.5F) - load) < 0.0001F);
    }
    v.update(2, 0.2F, false);
    CHECK(v.velocity() > 2);
    for (unsigned i = 1; i < 500; ++i) {
        v.update(2, 0.2F, false);
        if (i >= 19) {
            CHECK(v.velocity() == 2 && v.load() == 0);
        }
    }
    v.update(-1, 0, true);
    CHECK(v.velocity() == -1 && v.load() == 0);
}

static void wake_tests() {
    using drivers::WakeZero;
    const WakeZero::Offsets boot{2046, 2048, 2050};
    const std::array<std::uint16_t, 3> stable{2048, 2049, 2050};
    WakeZero good, moving, disconnected, biased, mismatch, lost, noisy;
    for (unsigned n = 0; n < WakeZero::window; ++n) {
        CHECK(good.select(boot) == boot);
        good.update(stable, boot, n % 2 ? 16383 : 0, true);
        moving.update(stable, boot, n == 40 ? 2 : 0, true);
        disconnected.update(n == 4 ? std::array<std::uint16_t, 3>{3300, 3300, 3300} : stable, boot, 0, true);
        biased.update({2055, 2057, 2059}, boot, 0, true);
        mismatch.update({2042, 2048, 2054}, boot, 0, true);
        lost.update(stable, boot, 0, n != 5);
        noisy.update({2064, 2048, 2050}, boot, 0, true);
    }
    const WakeZero::Offsets expected{2047.5F, 2048.75F, 2050};
    CHECK(good.select(boot) == expected);
    for (auto* bad : {&moving, &disconnected, &biased, &mismatch, &lost, &noisy}) {
        for (unsigned n = 0; n < 100; ++n) {
            bad->update(stable, boot, 0, true);
        }
        CHECK(bad->select(boot) == boot);
    }
}

static void current_tests() {
    using namespace drivers;
    for (int n = 0; n <= 4000; ++n) {
        const std::array<std::uint16_t, 3> before{static_cast<std::uint16_t>(n), 1900,
                                                  static_cast<std::uint16_t>(4000 - n)};
        const auto after = extend_low_side(before);
        for (unsigned k = 0; k < 3; ++k) {
            CHECK(after[k] <= before[k]);
            CHECK(after[k] >= 128 || after[k] == before[k]);
            CHECK(after[k] - after[0] == before[k] - before[0]);
            if (std::abs(n - 2000) <= 1636) {
                CHECK(current_window_valid(after[k], 0) && current_window_valid(after[k], 5));
            }
        }
    }
    // Observed A-window loss at 960 rpm with the previous 200-count floor.
    const auto shifted = extend_low_side({3615, 2511, 384});
    CHECK(shifted[0] == 3359 && shifted[1] == 2255 && shifted[2] == 128);
    CHECK(current_window_valid(shifted[0], 0));
    constexpr std::array<std::uint16_t, 10> levels{0, 20, 21, 2046, 2047, 2048, 2054, 4074, 4075, 4095};
    for (auto a : levels) {
        for (auto b : levels) {
            for (auto c : levels) {
                const auto fast = triplet(a, b, c);
                const auto reference = phase_reading(a, b, c, 0, 0);
                CHECK(fast.median == reference.counts && fast.valid == reference.valid);
                int trimmed = 0;
                for (auto x : {a, b, c}) {
                    trimmed += std::clamp(x - fast.median, -4, 4);
                }
                CHECK(fast.trimmed == trimmed);
                CHECK(fast.span == std::max({a, b, c}) - std::min({a, b, c}));
            }
        }
    }
    const auto pack = [](unsigned a, unsigned b) { return a | (b << 16); };
    const AdcRanks ranks{pack(2048, 2048),
                         pack(2049, 2050),
                         pack(2150, 2120),
                         pack(2047, 2700),
                         pack(2048, 2700),
                         pack(2049, 2700),
                         2048};
    const auto frame = decode_adc_frame(ranks, {2000, 2000, 2000});
    CHECK(frame.current_mask == 7 && frame.current[0] == 2049);
    CHECK(frame.thirds[0] == 3 && frame.thirds[1] == 2 && frame.thirds[2] == 0);
    CHECK(frame.c_weight >= 0 && frame.c_weight < 0.01F);
    // When the last C hold falls outside the valid interval, its contents
    // must not leak into the current observer through the refinement path.
    const auto partial = decode_adc_frame(ranks, {2000, 2000, 3450});
    CHECK(partial.current_mask == 7 && partial.c_weight < 0 && partial.thirds[2] == 0);
    constexpr float dt = drive::Controller::dt;
    for (unsigned phase = 0; phase < 3; ++phase) {
        for (const float speed : {-16.0F, 0.0F, 16.0F}) {
            CurrentEkf partial_filter;
            const AlphaBeta emf{0, speed * tau * motor_back_emf};
            for (unsigned n = 0; n < 200; ++n) {
                (void)partial_filter.update({}, 7, emf, emf, dt, {}, {{}, 0.2F});
            }
            // Even the eligible B samples had a large common transient.
            // A repeated change must still converge on subsequent samples.
            const auto mask = static_cast<std::uint8_t>(1U << phase);
            auto result = partial_filter.update({0.46F, 0.46F, 0.46F}, mask, emf, emf, dt);
            CHECK(std::abs(result.a) + std::abs(result.b) + std::abs(result.c) < 0.01F);
            for (unsigned i = 0; i < 12; ++i) {
                result = partial_filter.update({0.46F, 0.46F, 0.46F}, mask, emf, emf, dt);
            }
            const float tracked = phase == 0 ? result.a : phase == 1 ? result.b : result.c;
            CHECK(tracked > 0.35F && tracked < 0.47F);
        }
    }
    for (auto speed : {-6.0F, 0.0F, 2.0F, 6.0F}) {
        CurrentEkf filter;
        const AlphaBeta emf{0, speed * tau * motor_back_emf};
        CurrentApertures quiet{{}, 0.2F};
        for (unsigned n = 0; n < 1000; ++n) {
            const auto estimate = filter.update({}, 7, emf, emf, dt, {}, quiet);
            CHECK(estimate.a == 0 && estimate.b == 0 && estimate.c == 0);
        }
        // Correlated simultaneous A/B glitch, then an isolated late C spike.
        for (auto glitch : {Abc{0.24F, 0.17F, 0}, Abc{0, 0, -0.3F}, Abc{0.3F, 0, 0}}) {
            const auto result = clarke(filter.update(glitch, 7, emf, emf, dt, {}, quiet));
            CHECK(std::hypot(result.alpha, result.beta) < 0.02F);
            for (unsigned n = 0; n < 10; ++n) {
                const auto coast = clarke(filter.update({}, 0, emf, emf, dt, {}, quiet));
                CHECK(std::hypot(coast.alpha, coast.beta) < 0.02F);
            }
        }
        const auto step = filter.update({0.4F, -0.2F, -0.2F}, 7, emf, emf, dt, {}, quiet);
        CHECK(step.a > 0.2F);
        CHECK(std::abs(step.a + step.b + step.c) < 1.0e-6F);
    }
}

// A stationary shaft with correlated A/B noise and a separate C aperture.
// Measure the PWM applied to an independent winding, not the EKF's own RMS.
static void standstill_tests() {
    using namespace drive;
    constexpr float dt = Controller::dt;
    // A two-frame ADC burst should not drive a voltage pulse. A persistent
    // or a larger disturbance must still get a fast response.
    const CurrentApertures full{{}, 0.2F};
    const Abc step{.08F, -.04F, -.04F};
    CurrentEkf filter;
    CHECK(filter.update(step, 7, {}, {}, dt, {}, full, true).a < .002F);
    CHECK(filter.update(step, 7, {}, {}, dt, {}, full, true).a < .002F);
    CHECK(filter.update(step, 7, {}, {}, dt, {}, full, true).a > .03F);
    filter = {};
    CHECK(filter.update({.2F, -.1F, -.1F}, 7, {}, {}, dt, {}, full, true).a > .08F);
    for (auto mask : {0U, 3U, 7U}) {
        filter = {};
        (void)filter.update(step, 7, {}, {}, dt, {}, full, true);
        auto normal = filter;
        // No full ADC triplet, including a partial aperture with mask 7.
        const auto a = filter.update(step, mask, {}, {}, dt, {}, {}, true);
        const auto b = normal.update(step, mask, {}, {}, dt);
        CHECK(a.a == b.a && a.b == b.b && a.c == b.c);
    }

    constexpr float resistance = 10.1F;
    const float decay = std::exp(-0.5F * dt * resistance / 0.0015F);
    for (auto mode : {Mode::torque, Mode::velocity, Mode::mit, Mode::position, Mode::single_turn_position}) {
        MotorConfig motor;
        motor.calibrated = 1;
        Controller controller(motor);
        Command c;
        c.mode = mode;
        c.operational = true;
        c.cogging_enabled = false;
        c.mit_kd = 0.1F;
        c.max_torque = 214;
        Sample s{{}, 20, 0, 25, true, true, true, true};
        s.applied_voltage_valid = true;
        s.apertures.c_weight = 0.2F;
        s.encoder_counts = 0;
        AlphaBeta winding{}, queued{};
        const auto integrate = [&] {
            // Include a constant inverter error which still needs DC rejection.
            const float gain = (1 - decay) / resistance;
            winding.alpha = decay * winding.alpha + gain * (s.applied_voltage.alpha + 0.04F);
            winding.beta = decay * winding.beta + gain * (s.applied_voltage.beta - 0.06F);
        };
        double ua = 0, ub = 0, power = 0, current = 0;
        for (int tick = 0; tick < 8000; ++tick) {
            if (tick % 20 == 0) {
                c.controlword = tick == 0 ? 6 : tick == 20 ? 7 : 15;
                ++c.sequence;
                controller.command(c);
            }
            integrate();
            const float ab = .018F * std::sin(.73F * tick);
            const float b = winding.beta * (sqrt3 * .5F);
            s.current = {winding.alpha + ab, -.5F * winding.alpha + b + .92F * ab,
                         -.5F * winding.alpha - b + .017F * std::cos(1.73F * tick)};
            const auto out = controller.step(s);
            integrate();
            s.applied_voltage = queued;
            const auto volts = [](float duty) { return static_cast<int>(4000 * duty) * .005F; };
            queued = clarke({volts(out.duty.a), volts(out.duty.b), volts(out.duty.c)});
            if (tick >= 4000) {
                CHECK(out.enable && controller.telemetry().fault == Fault::none);
                ua += queued.alpha;
                ub += queued.beta;
                power += queued.alpha * queued.alpha + queued.beta * queued.beta;
                current += winding.alpha * winding.alpha + winding.beta * winding.beta;
            }
        }
        const double ripple = std::sqrt(power / 4000 - (ua * ua + ub * ub) / (4000. * 4000.));
        std::printf("Hold mode %d, PWM ripple %.2f mV, winding RMS %.2f mA\n", static_cast<int>(mode),
                    ripple * 1000, std::sqrt(current / 4000) * 1000);
        CHECK(ripple < .012 && std::sqrt(current / 4000) < .0015);
        // Compare a single, identical innovation after the same quiet run.
        // Losing either part of the prediction must restore normal gain.
        const auto response = [&](Sample sample, const Command& command) {
            auto copy = controller;
            copy.command(command);
            sample.current = {.04F, -.02F, -.02F};
            CHECK(copy.step(sample).enable);
            return std::abs(copy.telemetry().id);
        };
        CHECK(response(s, c) < .002F);
        auto invalid = s;
        invalid.applied_voltage_valid = false;
        CHECK(response(invalid, c) > .01F);
        invalid = s;
        invalid.encoder_ok = false;
        CHECK(response(invalid, c) > .01F);
        if (mode == Mode::torque) {
            auto moving = c;
            moving.torque = 30;
            CHECK(response(s, moving) > .01F);
        }
        if (mode == Mode::position) {
            // At a code edge a single new count spans the 1 ms speed
            // window. It must not switch the gain for just that millisecond.
            const auto move = [&](std::uint16_t code) {
                auto copy = controller;
                auto sample = s;
                sample.current = {};
                for (int n = 0; n < 48; ++n) {
                    sample.encoder_counts = n < 40 ? 1 : code;
                    sample.angle = sample.encoder_counts * (tau / encoder_cpr);
                    CHECK(copy.step(sample).enable);
                }
                sample.current = {.04F, -.02F, -.02F};
                CHECK(copy.step(sample).enable);
                CHECK(copy.telemetry().velocity > .040F);
                return std::abs(copy.telemetry().id);
            };
            CHECK(move(2) < .003F);
            CHECK(move(4) > .01F);
        }
        // The raw overcurrent latch must still operate during a quiet hold.
        s.current = {1.1F, -.55F, -.55F};
        for (int tick = 1; tick <= 10; ++tick) {
            CHECK(controller.step(s).enable == (tick < 10));
        }
        CHECK(controller.telemetry().fault == Fault::overcurrent);
    }
}

// Independent rotor and winding dynamics. Integrate in the stationary
// alpha-beta frame in half PWM steps, with a two-period voltage pipeline.
// Quantize only the rotor sensor and feed back the actual latched voltage.
static void damping_plant(float kd, float acceleration_per_amp, float delay,
                          drive::Mode mode = drive::Mode::mit, int amplitude = 2) {
    using namespace drive;
    constexpr float dt = Controller::dt;
    MotorConfig motor{};
    motor.calibrated = 1;
    Controller controller(motor);
    Command command{};
    command.operational = true;
    command.mode = mode;
    command.acceleration = command.deceleration = 40;
    command.mit_kd = kd;
    const bool high_speed = amplitude > 2;
    command.max_torque = high_speed ? 214 : 375;
    command.cogging_enabled = false;
    Sample s{{}, high_speed ? 20.3F : 23.3F, 0, 25, true, true, true, true};
    s.applied_voltage_valid = true;
    s.current_angle_delay = 31e-6F;
    s.voltage_angle_delay = 130e-6F;
    s.apertures.c_weight = 0.2F;
    AlphaBeta winding{}, queued{}, active{};
    double turns = 0.99;
    float speed = 0;
    double filtered = turns;
    const auto advance = [&](AlphaBeta voltage) {
        const double theta = turns * 2 * std::numbers::pi * motor.pole_pairs;
        const float sn = static_cast<float>(std::sin(theta)), cs = static_cast<float>(std::cos(theta));
        const float emf = 0.046F * tau * speed;
        constexpr float h = dt * 0.5F;
        winding.alpha += h / 0.0015F * (voltage.alpha - 8.35F * winding.alpha + sn * emf);
        winding.beta += h / 0.0015F * (voltage.beta - 8.35F * winding.beta - cs * emf);
        const float q = winding.beta * cs - winding.alpha * sn;
        const float load = 0.014F * std::tanh(speed * 20) + 0.002F * speed;
        speed += h * acceleration_per_amp * (q - load);
        turns += h * speed;
    };
    // Allow a full reversal with the 40 rev/s² profile and inspect the last 100 ms.
    const unsigned samples = high_speed ? 40000U : 5000U;
    for (int target : {amplitude, -amplitude, 0}) {
        float peak = 0;
        float overshoot = 0;
        unsigned rise = samples;
        double square = 0;
        for (unsigned n = 0; n < samples; ++n) {
            if (n % 20 == 0) {
                command.controlword = (target == amplitude && n < 40) ? (n == 0 ? 6 : 7) : 15;
                command.mit_velocity = static_cast<float>(target);
                command.velocity = static_cast<float>(target);
                command.mit_torque = 0.009F * target * motor.torque_constant;
                ++command.sequence;
                controller.command(command);
            }
            filtered += (turns - filtered) * (dt / (delay + dt));
            const auto code = static_cast<std::uint16_t>(std::lround(filtered * encoder_cpr) & 16383);
            s.encoder_counts = code;
            s.angle = code * (tau / encoder_cpr);
            s.encoder_ok = n % 307 != 306;
            s.current_mask = n % 173 == 172 ? 3 : 7;
            advance(active);
            const float b = winding.beta * (sqrt3 * 0.5F);
            s.current = {winding.alpha, -0.5F * winding.alpha + b, -0.5F * winding.alpha - b};
            if (n % 107 == 31 && s.current_mask == 7) {
                s.current.a += 0.17F;
                s.current.b += 0.13F;
            }
            s.applied_voltage = active;
            const auto output = controller.step(s);
            CHECK(controller.telemetry().fault == Fault::none);
            CHECK(std::abs(controller.telemetry().iq_target) <= (high_speed ? 0.171201F : 0.3F));
            CHECK(std::isfinite(speed) && std::abs(speed) < amplitude + 2);
            advance(active);
            active = queued;
            const auto u = output.duty;
            queued = output.enable ? clarke({u.a * s.bus_voltage, u.b * s.bus_voltage, u.c * s.bus_voltage})
                                   : AlphaBeta{};
            if (target != 0) {
                const auto directed = speed * (target < 0 ? -1.0F : 1.0F);
                overshoot = std::max(overshoot, directed - amplitude);
                if (directed >= 0.9F * amplitude) {
                    rise = std::min(rise, n);
                }
            }
            if (n >= samples - 2000) {
                const float error = speed - target;
                peak = std::max(peak, std::abs(error));
                square += error * error;
            }
        }
        const double rms = std::sqrt(square / 2000);
        std::printf("Kd %.2f inertia gain %.0f lag %.2f ms target %d RMS %.4f peak %.4f rev/s "
                    "overshoot %.4f rise %u\n",
                    kd, acceleration_per_amp, delay * 1e3, target, rms, peak, overshoot, rise);
        CHECK(rms < 0.04 && peak < 0.12F);
        if (mode == Mode::mit && target != 0) {
            // Includes the startup handshake for +2 and full reversal for -2.
            CHECK(overshoot < 0.15F);
            CHECK(rise < 300U);
        }
    }
}

int main() {
    window_tests();
    encoder_tests();
    velocity_observer_tests();
    harmonic_tests();
    wake_tests();
    current_tests();
    standstill_tests();
    for (float kd : {0.02F, 0.05F, 0.2F, 0.5F, 1.5F}) {
        for (float gain : {2600.F, 3500.F, 4200.F, 5200.F, 6100.F}) {
            for (float delay : {0.0F, 0.00045F, 0.0008F}) {
                damping_plant(kd, gain, delay);
            }
        }
    }
    for (float gain : {2600.0F, 4200.0F, 6100.0F}) {
        damping_plant(0, gain, 0.0004F, drive::Mode::velocity);
    }
    // Exercise the G2208 velocity gain transitions in both directions at the
    // installed 214 per mille limit, with jitter and intermittent two-phase sensing.
    damping_plant(0, 4200.F, 31.e-6F, drive::Mode::velocity, 30);
}

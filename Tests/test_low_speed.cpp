// Verify the physical rotor separately from the controller's reported speed.
// The simulated winding, friction and mounting error are regression stimuli.
#include "low_speed_trace.hpp"
#include "roller/drive/controller.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

using namespace roller::control;
using namespace roller::drive;

static void check(bool predicate, int line) {
    if (!predicate) {
        std::fprintf(stderr, "Low-speed regression at line %d\n", line);
        std::exit(1);
    }
}
#define CHECK(x) check((x), __LINE__)

namespace {
struct Stats {
    double total{}, square{};
    unsigned count{};
    void add(double value) {
        total += value;
        square += value * value;
        ++count;
    }
    double mean() const {
        return total / count;
    }
    double sd() const {
        return std::sqrt(std::max(0., square / count - mean() * mean()));
    }
};

constexpr double turn = 2 * std::numbers::pi;
double raw(double position) {
    return position + (27 * std::sin(2 * turn * position) + 4 * std::cos(turn * position)) / encoder_cpr;
}
EncoderTable table() {
    EncoderTable result;
    result.enabled = 1;
    for (unsigned k = 0; k < result.size; ++k) {
        const double p = double(k) / result.size;
        double angle = p;
        for (unsigned n = 0; n < 3; ++n) {
            angle += p - raw(angle);
        }
        result.correction_q6[k] =
            static_cast<std::int16_t>(std::lround((angle - p) * encoder_cpr * result.scale));
    }
    CHECK(result.valid(motor_pole_pairs));
    return result;
}

struct Response {
    Stats physical, feedback, current;
    float minimum = 100;
};

// Rounded mechanical terms from the first complete G2208 sweep. The
// simulation keeps this load fixed when the controller table changes.
float periodic_load(double position) {
    struct Tone {
        int order;
        double milliamps, phase;
    };
    constexpr Tone tones[]{{12, 14.59, -2.074}, {14, 13.62, -2.986}, {28, 10.06, -.999}, {36, 9.58, -1.491},
                           {24, 7.62, -2.329},  {7, 5.70, -1.918},   {48, 2.11, 1.128},  {13, 1.39, .876},
                           {38, 1.34, -3.070},  {70, 1.00, 1.872},   {26, .94, -3.013},  {42, .87, 2.257}};
    const double theta = raw(position) * turn;
    double current = 0;
    for (const auto& t : tones) {
        current += t.milliamps * std::cos(t.order * theta - t.phase);
    }
    return static_cast<float>(current * .001);
}

Response run(Mode mode, float target, float kd, bool enabled, float inertia_gain, float sensor_lag) {
    constexpr float dt = Controller::dt;
    MotorConfig motor;
    motor.calibrated = 1;
    motor.electrical_offset = cogging::reference_offset;
    Controller control(motor, software_sincos, table());
    Command c;
    c.operational = true;
    c.mode = mode;
    c.acceleration = c.deceleration = 2;
    c.mit_kd = kd;
    c.max_torque = 214;
    c.cogging_enabled = enabled;
    Sample s{{}, 19.3F, 0, 32, true, true, true, true};
    s.applied_voltage_valid = true;
    s.current_angle_delay = 31e-6F;
    s.voltage_angle_delay = 130e-6F;
    s.apertures.c_weight = .2F;
    AlphaBeta winding{}, active{}, queued{};
    double angle = .988;
    double sensed = angle;
    float speed = 0;
    const float sign = std::copysign(1.F, target);
    const auto integrate = [&] {
        const float theta = static_cast<float>(angle * turn * motor.pole_pairs) - motor.electrical_offset;
        const auto sc = software_sincos(theta);
        const float emf = .046F * tau * speed;
        constexpr float h = dt * .5F;
        winding.alpha += h / .0015F * (active.alpha - 8.35F * winding.alpha + sc.sine * emf);
        winding.beta += h / .0015F * (active.beta - 8.35F * winding.beta - sc.cosine * emf);
        const float q = winding.beta * sc.cosine - winding.alpha * sc.sine;
        const float load = .014F * std::tanh(160.F * speed) + .002F * speed + periodic_load(angle);
        speed += h * inertia_gain * (q - load);
        angle += h * speed;
    };
    Response result;
    double start = angle;
    // Do not end the measurement part-way through a periodic load.
    for (unsigned n = 0; n < 600000; ++n) {
        if (n % 20 == 0) {
            c.controlword = n == 0 ? 6 : n == 20 ? 7 : 15;
            c.mit_velocity = slew(c.mit_velocity, target, 2, .001F);
            c.velocity = target;
            ++c.sequence;
            control.command(c);
        }
        sensed += (angle - sensed) * (dt / (dt + sensor_lag));
        const double noise = .25 * std::sin(.71 * n) + .14 * std::cos(1.13 * n);
        const auto code =
            static_cast<std::uint16_t>(std::lround(raw(sensed) * encoder_cpr + noise) & (encoder_cpr - 1));
        s.encoder_counts = code;
        s.angle = code * (tau / encoder_cpr);
        s.encoder_ok = n % 1201 != 1200;
        integrate();
        const float b = winding.beta * (sqrt3 * .5F);
        s.current = {winding.alpha, -.5F * winding.alpha + b, -.5F * winding.alpha - b};
        s.applied_voltage = active;
        const auto out = control.step(s);
        integrate();
        active = queued;
        const auto u = out.duty;
        queued = out.enable ? clarke({u.a * s.bus_voltage, u.b * s.bus_voltage, u.c * s.bus_voltage})
                            : AlphaBeta{};
        const auto& t = control.telemetry();
        CHECK(t.fault == Fault::none && std::abs(t.iq_target) <= .17121F);
        CHECK(std::isfinite(speed) && std::abs(speed) < 2.F);
        if (n < 12000) {
            start = angle;
            continue;
        }
        result.minimum = std::min(result.minimum, speed * sign);
        result.physical.add(speed);
        result.feedback.add(t.velocity);
        result.current.add(t.iq_target);
        if ((angle - start) * sign >= 1.) {
            break;
        }
    }
    CHECK((angle - start) * sign >= 1.);
    std::printf("%s %.2f %.2f %d | mean %.3f physical %.3f reported %.3f min %.3f current %.2f mA\n",
                mode == Mode::mit ? "MIT" : "Vel", target, kd, enabled, result.physical.mean() * 60,
                result.physical.sd() * 60, result.feedback.sd() * 60, result.minimum * 60,
                result.current.sd() * 1000);
    return result;
}

void test_feedforward() {
    CoggingFeedforward ff;
    // Reject a DC term or a spurious twice-per-turn component in the
    // quantized table. The dominant G2208 orders are 12 and 14.
    double second_cos = 0, second_sin = 0;
    int sum = 0;
    const auto& codes = cogging::current_100ua;
    for (unsigned i = 0; i < codes.size(); ++i) {
        const double argument = 2 * turn * i / codes.size();
        sum += codes[i];
        second_cos += codes[i] * std::cos(argument);
        second_sin += codes[i] * std::sin(argument);
    }
    const double scale = 1.e-4 * cogging::gain * CoggingFeedforward::damping_gain;
    CHECK(sum == 0);
    CHECK(2 * scale * std::hypot(second_cos, second_sin) / codes.size() < .001);
    CHECK(CoggingFeedforward::peak > .02F && CoggingFeedforward::peak <= .06F);
    constexpr float advance = .00013F + 1.F / (tau * current_bandwidth);
    constexpr float age = .00005F;
    CHECK(ff.current(.4F, 1.F, age, .6F) == 0);
    for (float v : {-.5F, -.1F, -.04F, 0.F, .04F, .1F, .5F}) {
        ff.schedule(v, .8F, advance);
        double dc = 0;
        for (unsigned i = 0; i < 4096; ++i) {
            const float phase = i * (tau / 4096);
            const float rotor = motor_pole_pairs * phase - cogging::reference_offset;
            const float shifted =
                phase + tau * (v * (advance + cogging::extra_lead_s + age) +
                               cogging::phase_lead_counts / encoder_cpr * std::clamp(v * 10, -1.F, 1.F));
            const float predicted = CoggingFeedforward::damping_gain * cogging_lookup(shifted) +
                                    v * cogging::sixth_a_per_rev_s * std::cos(6 * rotor);
            const float actual = ff.current(phase, v * tau, age, std::cos(rotor));
            CHECK(std::abs(actual) <= CoggingFeedforward::peak);
            CHECK(std::abs(actual - std::clamp(predicted, -CoggingFeedforward::peak,
                                               CoggingFeedforward::peak)) < .00001F);
            dc += actual;
        }
        CHECK(std::abs(dc / 4096) < .00006);
    }
    ff.schedule(.5F, 0, advance);
    CHECK(std::abs(ff.current(.25F, .5F * tau, 0, 1) - cogging_lookup(.25F + .5F * tau * advance)) < 1.e-6F);
    ff.schedule(2, 1, advance);
    CHECK(std::abs(ff.current(.25F, 2 * tau, 0, 1) - 1.06F * cogging_lookup(.25F + 2 * tau * advance)) <
          1.e-6F);
    for (float sign : {-1.F, 1.F}) {
        for (float speed : {9.F, 13.F, 17.F, 24.F}) {
            const float v = sign * speed;
            ff.schedule(v, 1, advance);
            const float envelope = speed <= 9 ? 1.F : speed >= 17 ? 0.F : .5F;
            const float expected =
                envelope * CoggingFeedforward::damping_gain * cogging_lookup(.25F + v * tau * advance);
            CHECK(std::abs(ff.current(.25F, v * tau, 0, 1) - expected) < 1.e-6F);
        }
    }
    ff.schedule(-.5F, 1, advance);
    ff.reset();
    CHECK(ff.current(.25F, -.5F * tau, 0, 1) == 0);
}
} // namespace

int main() {
    test_feedforward();
    roller::bench::SpeedMonitor monitor;
    for (int sign : {-1, 1}) {
        monitor.start(sign * 2);
        for (int i = -24; i < 26; ++i) {
            monitor.push(static_cast<unsigned>(i * sign) & 16383U);
        }
        CHECK(monitor.summary.windows == 40 && monitor.summary.sum == 400 && monitor.summary.squares == 4000);
        CHECK(monitor.summary.minimum == 10 && monitor.summary.maximum == 10 && !monitor.summary.slow);
        for (int i = 0; i < 18; ++i) {
            monitor.push(static_cast<unsigned>(25 * sign) & 16383U);
        }
        CHECK(monitor.summary.minimum == 0 && monitor.summary.slow == 10 && monitor.summary.longest == 10);
        monitor.push(16384);
        for (int i = 0; i < 10; ++i) {
            monitor.push(1);
        }
        CHECK(monitor.summary.invalid == 1 && monitor.summary.windows == 58);
    }
    for (auto mode : {Mode::mit, Mode::velocity}) {
        for (float target : {.5F, -.5F}) {
            const auto base = run(mode, target, .2F, false, 4200, .00045F);
            const auto comp = run(mode, target, .2F, true, 4200, .00045F);
            CHECK(comp.physical.sd() < base.physical.sd() * .6);
            CHECK(comp.minimum > .3F);
            const double droop = std::abs(target) - std::abs(comp.physical.mean());
            if (mode == Mode::mit) {
                const double expected = .015 * motor_torque_constant / .2;
                CHECK(std::abs(droop - expected) < .002);
            } else {
                CHECK(std::abs(droop) < .005);
            }
        }
        for (float target : {.1F, -.2F}) {
            const auto slow = run(mode, target, .2F, true, 4200, .00045F);
            CHECK(slow.minimum > 0 && slow.physical.sd() < .02);
        }
    }
}

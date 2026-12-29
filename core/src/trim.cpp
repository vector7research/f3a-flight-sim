#include "f3a/trim.hpp"

#include <array>
#include <cmath>

namespace f3a {
namespace {
constexpr int kN = 6;
using Vec6 = std::array<double, kN>;

double throw_of(const Aircraft& ac, Channel ch) {
    for (const auto& s : ac.surfaces)
        if (s.control.channel == ch) return s.control.max_deflection;
    return 0.0;
}

struct Bench {
    explicit Bench(const Aircraft& ac) : sim(ac), neutral(ac.neutral) {
        sim.reset_in_air({150, 0, -300}, 0, 20);
        sim.steady_motor = true;
        throws = {throw_of(ac, Channel::Aileron), throw_of(ac, Channel::Elevator), throw_of(ac, Channel::Rudder)};
    }
    void put(const Vec6& u, double speed, const Vec3& omega, Vec3& f, Vec3& m) {
        RigidState& s = sim.mutable_state();
        s.att = Quat{};
        s.vel = Vec3{std::cos(u[0]) * std::cos(u[1]), std::sin(u[1]), std::sin(u[0]) * std::cos(u[1])} * speed;
        s.omega = omega;
        s.servo = {(u[2] + neutral[0]) * throws[0], (u[3] + neutral[1]) * throws[1], (u[4] + neutral[2]) * throws[2], 0};
        s.prop_omega = std::max(u[5], 0.0) * 300;
        for (int i = 0; i < 40; ++i) sim.evaluate(f, m, 0.02);
    }
    Simulator sim;
    std::array<double, 3> neutral, throws;
};

bool solve(std::array<std::array<double, kN + 1>, kN>& a, Vec6& x) {
    for (int c = 0; c < kN; ++c) {
        int p = c;
        for (int r = c + 1; r < kN; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[p][c])) p = r;
        if (std::fabs(a[p][c]) < 1e-12) return false;
        std::swap(a[c], a[p]);
        for (int r = 0; r < kN; ++r) {
            if (r == c) continue;
            double k = a[r][c] / a[c][c];
            for (int j = c; j <= kN; ++j) a[r][j] -= k * a[c][j];
        }
    }
    for (int i = 0; i < kN; ++i) x[i] = a[i][kN] / a[i][i];
    return true;
}
}

TrimPoint trim_level(const Aircraft& ac, double speed, double bank) {
    Bench b(ac);
    const double w = ac.mass * kG;
    auto off = [&](const Vec6& u) {
        Vec3 f, m;
        b.put(u, speed, {}, f, m);
        Vec3 x = normalized(b.sim.state().vel);
        Vec3 z = normalized(Vec3{0, 0, 1} - x * x.z), y = cross(z, x);
        Vec3 down = z * std::cos(bank) + y * std::sin(bank);
        f += down * w;
        return Vec6{f.x / w, f.y / w, f.z / w, m.x / (w * ac.mac), m.y / (w * ac.mac), m.z / (w * ac.mac)};
    };
    const double up = std::cos(bank), side = std::sin(bank);
    Vec6 u{deg(3) * up, deg(-10) * side, 0, 0, -0.3 * side, ac.propulsion.rpm_ratio};
    TrimPoint t;
    for (int it = 0; it < 25; ++it) {
        Vec6 r = off(u);
        double worst = 0;
        for (double v : r) worst = std::max(worst, std::fabs(v));
        if (worst < 1e-5) { t.ok = true; break; }
        std::array<std::array<double, kN + 1>, kN> a{};
        for (int j = 0; j < kN; ++j) {
            Vec6 v = u;
            const double h = 1e-3;
            v[j] += h;
            Vec6 q = off(v);
            for (int i = 0; i < kN; ++i) a[i][j] = (q[i] - r[i]) / h;
        }
        for (int i = 0; i < kN; ++i) a[i][kN] = -r[i];
        Vec6 d{};
        if (!solve(a, d)) break;
        double biggest = 0;
        for (double v : d) biggest = std::max(biggest, std::fabs(v));
        const double step = std::min(1.0, 0.15 / std::max(biggest, 1e-9));
        for (int i = 0; i < kN; ++i) u[i] += step * d[i];
    }
    t.alpha = u[0]; t.beta = u[1];
    t.aileron = u[2]; t.elevator = u[3]; t.rudder = u[4];
    t.rpm = u[5] * 300 * 60 / (2 * kPi);
    for (int i = 2; i < 5; ++i) t.ok = t.ok && std::fabs(u[i]) <= 1.0;
    return t;
}

bool trim_neutral(Aircraft& ac, double speed) {
    ac.neutral = {0, 0, 0};
    TrimPoint t = trim_level(ac, speed);
    if (t.ok) ac.neutral = {t.aileron, t.elevator, t.rudder};
    return t.ok;
}

Handling measure_handling(const Aircraft& ac, double speed) {
    Handling h;
    TrimPoint up = trim_level(ac, speed, 0), inv = trim_level(ac, speed, kPi);
    h.ele_zero_lift = 0.5 * (up.elevator + inv.elevator);
    h.ele_per_accel = 0.5 * (up.elevator - inv.elevator) * speed * speed / kG;
    const double fast = 1.1 * speed;
    TrimPoint r = trim_level(ac, fast, kPi / 2), l = trim_level(ac, fast, -kPi / 2);
    h.rud_per_accel = 0.5 * (l.rudder - r.rudder) * fast * fast / kG;

    Bench b(ac);
    Vec6 u{up.alpha, up.beta, up.aileron, up.elevator, up.rudder, up.rpm * 2 * kPi / 60 / 300};
    Vec3 f0, m0, f1, m1;
    Vec6 lo = u, hi = u;
    lo[0] -= deg(1);
    hi[0] += deg(1);
    b.put(lo, speed, {}, f0, m0);
    b.put(hi, speed, {}, f1, m1);
    h.static_margin = (m1.y - m0.y) / (f1.z - f0.z) / ac.mac;

    u = {0, 0, 1, h.ele_zero_lift, 0, u[5]};
    double a = 0, c = 25;
    for (int i = 0; i < 30; ++i) {
        double p = 0.5 * (a + c);
        b.put(u, speed, {p, 0, 0}, f0, m0);
        (m0.x > 0 ? a : c) = p;
    }
    h.roll_per_stick = 0.5 * (a + c) / speed;
    return h;
}
}

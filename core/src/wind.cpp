#include "f3a/wind.hpp"

#include <algorithm>
#include <cmath>

namespace f3a {
namespace {
constexpr int kShells = 56;
constexpr int kPerShell = 4;
constexpr double kKMin = 2 * kPi / 3000.0;
constexpr double kKMax = 2 * kPi / 0.6;

double smoothstep(double a, double b, double x) {
    double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3 - 2 * t);
}

double ring_radius(double a) { return 620.0 + 140.0 * std::sin(2 * a + 1.0) + 60.0 * std::sin(5 * a); }
bool ring_gap(double a) { return std::sin(3 * a + 0.7) + 0.5 * std::sin(7 * a) > 1.1; }

double log_profile(const Environment& env, double h) {
    if (h <= env.roughness) return 0.0;
    return std::log(h / env.roughness) / std::log(10.0 / env.roughness);
}
}

void WindModel::reset(const Environment& env) {
    rng_.seed(env.seed);
    modes_.clear();
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    const double a = 1.339 * env.turbulence_scale;
    const double r = std::pow(kKMax / kKMin, 1.0 / (kShells - 1));
    double total = 0;
    std::vector<double> e(kShells);
    for (int i = 0; i < kShells; ++i) {
        double k = kKMin * std::pow(r, i);
        double dk = k * (std::sqrt(r) - 1.0 / std::sqrt(r));
        double ak = a * k;
        e[i] = std::pow(ak, 4) / std::pow(1 + ak * ak, 17.0 / 6.0) / k * dk;
        total += e[i];
    }
    for (int i = 0; i < kShells; ++i) {
        double k = kKMin * std::pow(r, i);
        for (int j = 0; j < kPerShell; ++j) {
            double cz = 2 * uni(rng_) - 1, ph = 2 * kPi * uni(rng_);
            double sz = std::sqrt(1 - cz * cz);
            Vec3 kd{sz * std::cos(ph), sz * std::sin(ph), cz};
            Vec3 t1 = normalized(std::fabs(kd.z) < 0.9 ? cross(kd, Vec3{0, 0, 1}) : cross(kd, Vec3{1, 0, 0}));
            Vec3 t2 = cross(kd, t1);
            double psi = 2 * kPi * uni(rng_);
            Mode m;
            m.k = kd * k;
            m.dir = t1 * std::cos(psi) + t2 * std::sin(psi);
            m.amp = std::sqrt(6.0 * e[i] / total / kPerShell);
            m.phase = 2 * kPi * uni(rng_);
            modes_.push_back(m);
        }
    }
    drift_ = {};
    t_ = 0;
    surge_ = 0;
    wander_ = 0;
}

void WindModel::update(const Environment& env, double dt) {
    if (modes_.empty()) reset(env);
    t_ += dt;
    Vec3 dir{-std::cos(env.wind_from + wander_), -std::sin(env.wind_from + wander_), 0};
    drift_ += dir * (env.wind_speed * (1 + surge_) * log_profile(env, 20.0) * dt);
    if (env.gustiness > 0) {
        const double ts = 15.0, tw = 40.0;
        double ss = 0.20 * env.gustiness, sw = deg(12) * env.gustiness;
        surge_ += -surge_ * dt / ts + ss * std::sqrt(2 * dt / ts) * gauss_(rng_);
        wander_ += -wander_ * dt / tw + sw * std::sqrt(2 * dt / tw) * gauss_(rng_);
    } else {
        surge_ = wander_ = 0;
    }
}

Vec3 WindModel::field(const Vec3& p) const {
    Vec3 x = p - drift_;
    Vec3 u{};
    for (const auto& m : modes_) u += m.dir * (m.amp * std::cos(dot(m.k, x) + m.phase));
    return u;
}

Vec3 WindModel::sigmas(const Environment& env, double h) const {
    if (env.turbulence <= 0 || env.wind_speed <= 0) return {};
    double w20 = env.wind_speed * log_profile(env, 6.1);
    double hft = std::max(h, 3.0) / 0.3048;
    double sw = 0.1 * w20 * env.turbulence;
    double su = sw / std::pow(0.177 + 0.000823 * std::min(hft, 1000.0), 0.4);
    return {su, su, sw};
}

double WindModel::tree_distance(const Environment& env, const Vec3& pos) const {
    double a = env.wind_from + wander_;
    double fx = std::cos(a), fy = std::sin(a);
    double s = 0;
    for (int i = 0; i < 4; ++i) {
        double x = pos.x + fx * s, y = pos.y + fy * s;
        double az = std::atan2(y, x);
        double R = ring_radius(az);
        double b = pos.x * fx + pos.y * fy;
        double c = pos.x * pos.x + pos.y * pos.y - R * R;
        double disc = b * b - c;
        if (disc < 0) return 1e9;
        s = -b + std::sqrt(disc);
    }
    double az = std::atan2(pos.y + fy * s, pos.x + fx * s);
    return ring_gap(az) || s < 0 ? 1e9 : s;
}

Vec3 WindModel::mean_at(const Environment& env, const Vec3& p) const {
    double h = -p.z;
    if (env.wind_speed <= 0 || h <= env.roughness) return {};
    double v = env.wind_speed * (1 + surge_) * log_profile(env, h);
    if (env.tree_wake) {
        const double H = kTreeHeight;
        double d = tree_distance(env, p);
        v *= 1.0 - 0.6 * std::exp(-d / (10 * H)) * (1.0 - smoothstep(H, 3 * H, h));
    }
    double a = env.wind_from + wander_;
    return Vec3{-std::cos(a), -std::sin(a), 0} * std::max(v, 0.0);
}

Vec3 WindModel::at(const Environment& env, const Vec3& p) const {
    Vec3 w = mean_at(env, p);
    Vec3 sg = sigmas(env, -p.z);
    if (sg.z <= 0) return w;
    if (env.tree_wake) {
        const double H = kTreeHeight;
        double d = tree_distance(env, p);
        sg = sg * (1.0 + 1.5 * std::exp(-d / (15 * H)) * (1.0 - smoothstep(1.5 * H, 4 * H, -p.z)));
    }
    double a = env.wind_from + wander_;
    Vec3 eu{-std::cos(a), -std::sin(a), 0}, ev{std::sin(a), -std::cos(a), 0};
    Vec3 f = field(p);
    return w + eu * (sg.x * dot(f, eu)) + ev * (sg.y * dot(f, ev)) + Vec3{0, 0, sg.z * f.z};
}
}

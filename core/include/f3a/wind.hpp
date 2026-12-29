// Wind: mean wind, gusts and turbulence as a field in space
#pragma once

#include <cstdint>
#include <random>
#include <vector>

#include "f3a/math.hpp"

namespace f3a {
struct Environment {
    double air_density = 1.225;   // kg/m^3
    double wind_speed = 0.0;      // m/s at 10 m height
    double wind_from = 0.0;
    double roughness = 0.03;
    double turbulence = 0.0;
    double turbulence_scale = 60; // m, von Karman length scale of the field
    double gustiness = 0.0;
    bool tree_wake = true;
    uint32_t seed = 1;            // turbulence field and gust sequence
};

class WindModel {
public:
    void reset(const Environment& env);
    void update(const Environment& env, double dt);
    Vec3 at(const Environment& env, const Vec3& pos) const;
    Vec3 mean_at(const Environment& env, const Vec3& pos) const;
    Vec3 field(const Vec3& pos) const;
    Vec3 sigmas(const Environment& env, double h) const;
    double tree_distance(const Environment& env, const Vec3& pos) const;
    static constexpr double kTreeHeight = 15.0;

    double time() const { return t_; }
    double surge() const { return surge_; }
    double wander() const { return wander_; }

private:
    struct Mode { Vec3 k; Vec3 dir; double amp; double phase; };
    std::vector<Mode> modes_;
    Vec3 drift_;
    double t_ = 0;
    double surge_ = 0;     // fractional change of the mean wind speed
    double wander_ = 0;    // rad, direction offset
    std::mt19937 rng_;
    std::normal_distribution<double> gauss_{0.0, 1.0};
};
}  // namespace f3a

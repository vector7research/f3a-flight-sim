// 6-DOF flight simulator for F3A pattern aircraft
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <random>
#include <vector>

#include "f3a/aero.hpp"
#include "f3a/aircraft.hpp"
#include "f3a/box.hpp"
#include "f3a/wind.hpp"

namespace f3a {
struct Controls {
    double throttle = 0;  // 0..1
    double aileron = 0;   // -1..1, + = roll right
    double elevator = 0;  // -1..1, + = stick back (nose up)
    double rudder = 0;    // -1..1, + = nose right
    double flap = 0;
};

struct RigidState {
    Vec3 pos;     // world, m
    Vec3 vel;     // world, m/s
    Quat att;     // body -> world
    Vec3 omega;   // body rates p, q, r (rad/s)
    double prop_omega = 0;  // rad/s
    double gov_target = 0;
    double gov_int = 0;     // governor: integrator (duty)
    double esc_duty = 0;    // governor: last PWM duty
    std::array<double, 4> servo{0, 0, 0, 0};
    double time = 0;
};

struct Telemetry {
    double time = 0;
    Vec3 pos, vel, omega, accel_body;
    double roll = 0, pitch = 0, yaw = 0;   // rad
    double airspeed = 0, alpha = 0, beta = 0;
    double load_factor = 0;                // g, along -z body
    double rpm = 0, thrust = 0;
    double rpm_target = 0;                 // governor target (0 in throttle mode)
    Vec3 wind;                             // wind at the CG, world frame, m/s
    double stall_left = 0, stall_right = 0;
    double stall_tail = 0;
    bool on_ground = false;
    bool crashed = false;
    BoxStatus box;
    Controls controls;
    std::array<double, 4> servo{0, 0, 0, 0};
};

struct Strip {
    int surface = 0;
    Vec3 pos;       // quarter-chord point, body frame
    Vec3 ec, en;    // chord (toward LE) and normal unit vectors
    double chord = 0, area = 0;
    double control = 0;
    double hinge = 0;        // share of the chord behind the hinge there
    Vec3 left, right;
    double f = 1.0;
    double alpha_prev = 0.0;
    bool alpha_valid = false;
    double alpha = 0, cl = 0;
    double gamma = 0;        // circulation, m^2/s
};

Vec3 horseshoe(const Vec3& p, const Vec3& left, const Vec3& right);

class Simulator {
public:
    explicit Simulator(Aircraft aircraft, Environment env = {}, BoxConfig box = {});

    void reset_on_ground(double y = -30.0, double heading = deg(90));
    void reset_in_air(const Vec3& pos, double heading, double airspeed);

    void set_controls(const Controls& c) { controls_ = c; }
    const Controls& controls() const { return controls_; }

    void step(double dt);
    double advance(double real_dt, const std::function<void()>& per_step = {});

    bool steady_motor = false;

    const RigidState& state() const { return s_; }
    const RigidState& previous() const { return prev_; }
    RigidState& mutable_state() { return s_; }
    void evaluate(Vec3& force_body, Vec3& moment_body, double dt) {
        Forces f = compute_forces(dt);
        force_body = f.force_body;
        moment_body = f.moment_body;
    }
    Telemetry telemetry() const;
    bool crashed() const { return crashed_; }

    const Aircraft& aircraft() const { return ac_; }
    void set_aircraft(Aircraft aircraft);
    void reset_wind() { wind_.reset(env_); }
    const WindModel& wind() const { return wind_; }
    Vec3 wind_at_point(const Vec3& pos_world) const { return wind_at(pos_world); }
    const BoxConfig& box() const { return box_; }
    Environment& environment() { return env_; }
    const Environment& environment() const { return env_; }
    const std::vector<Strip>& strips() const { return strips_; }
    const std::vector<double>& group_downwash() const { return group_downwash_; }
    const std::vector<Vec3>& surface_moments() const { return surface_moments_; }
    Vec3 fuselage_moment() const { return fuselage_moment_; }
    Vec3 prop_moment() const { return prop_moment_; }

    double fixed_dt = 1.0 / 1000.0;
    int max_substeps = 200;

private:
    struct Forces {
        Vec3 force_body;   // aerodynamic + thrust + gear, body frame
        Vec3 moment_body;
        Vec3 gear_force_world;
        double prop_torque = 0;   // aerodynamic torque on the props (all), N m
        double motor_torque = 0;
        double thrust = 0;
        bool on_ground = false;
    };

    void build_strips();
    void build_interference();
    Vec3 wind_at(const Vec3& pos_world) const;
    void update_esc(double dt);
    Forces compute_forces(double dt);

    Aircraft ac_;
    Environment env_;
    BoxConfig box_;
    Mat3 inertia_inv_;
    std::vector<Strip> strips_;
    RigidState s_, prev_;
    Controls controls_;
    double accumulator_ = 0;
    double downwash_ = 0;       // rad, lagged downwash at the tail
    struct Influence { int on, from; Vec3 k; double bend; };
    std::vector<Influence> influence_;
    std::vector<Vec3> induced_;             // per strip, body frame, m/s
    std::vector<double> bend_;              // per strip, m/s
    std::vector<double> group_downwash_;    // rad at the tail per CL of each wing
    std::vector<double> group_cl_, group_area_;
    WindModel wind_;
    bool crashed_ = false;
    bool on_ground_ = false;
    Vec3 last_accel_body_;
    double last_thrust_ = 0;
    std::vector<Vec3> surface_moments_;
    Vec3 fuselage_moment_, prop_moment_;
};
}  // namespace f3a

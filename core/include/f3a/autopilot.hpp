// Autopilot: flies a reference flight through the flight model with stick inputs only
#pragma once

#include <string>
#include <vector>

#include "f3a/sim.hpp"
#include "f3a/trim.hpp"

namespace f3a {
struct RefSample {
    double t = 0;
    Vec3 pos, vel;   // world (box frame: x out, y right, z down)
    Quat att;        // body -> world
    double speed = 0;
    Vec3 rates;      // body p, q, r (rad/s)
    int figure = 0;
    int kind = 0;    // see Autopilot::Kind
};

struct RefFigure {
    int number = 0;
    double t0 = 0, t1 = 0;
    std::string name;
};

class Autopilot {
public:
    enum Kind { Track = 0, Snap = 1, SpinKind = 2, StallTurnKind = 3, Ground = 4 };

    bool load(const std::string& csv_path, std::string* error = nullptr);
    bool parse(const std::string& text, std::string* error = nullptr);
    bool loaded() const { return !ref_.empty(); }

    void learn(const Aircraft& ac) { handling_ = measure_handling(ac); }
    const Handling& handling() const { return handling_; }
    void start(Simulator& sim, double t);
    Controls update(const Simulator& sim, double dt);

    bool finished() const { return finished_; }
    double ref_time() const { return tau_; }
    int figure() const;                       // figure being flown (0 between figures)
    std::string figure_name() const;
    int next_figure() const;
    std::string figure_name(int number) const;
    RefSample sample_at(double t) const { return sample(t); }
    const char* phase() const;                // what the pilot is doing, for the HUD
    double cross_track() const { return xtrack_; }
    const std::vector<RefFigure>& figures() const { return figs_; }
    const std::vector<RefSample>& reference() const { return ref_; }

    double k_pos = 1.2, k_vel = 2.2;           // cross-track spring (1/s^2) and damper (1/s)
    double k_roll = 5.0;                       // roll attitude -> roll rate (1/s)
    double k_q = 0.35, k_r = 0.35;            // pitch / yaw rate error -> stick (per rad/s)
    double lead = 0.15;
    double lead_roll = 0.08;
    double snap_out = 3.0;
    double spin_reverse_lead = 0.30;
    double spin_reverse_aileron = 0.6;         // aileron with it, the same way
    double spin_stop_lead = 0.40;              // rad it still turns while it is let go
    double snap_lead = 0.10;
    double idle_up = 0.3;
    double pivot_climb = 5.0;
    double pivot_ease = 8.0;
    double pivot_hold = 0.4;                   // throttle until the nose is over
    double pivot_thr = 0.12;                   // and from there on
    double pivot_fly = 11.0;
    double pivot_ahead = 6.0;
    double thr_rate = 0.3;
    double thr_lead = 0.8;                     // s it moves ahead of a climb or descent
    double thr_gain = 0.05;                    // speed error -> throttle (per m/s)

private:
    RefSample sample(double t) const;
    Vec3 curvature(double t) const;           // d(tangent)/ds at reference time t (1/m)
    double nearest(const Vec3& p, const Vec3& v, double lo, double hi) const;
    void begin_open_loop(const Simulator& sim, int kind);
    Controls fly(const Simulator& sim, double dt);
    Controls open_loop(const Simulator& sim, double dt);
    Controls hands(const Controls& want, double dt);
    Controls ground_roll(const Simulator& sim, double dt);

    Handling handling_;
    std::vector<RefSample> ref_;
    std::vector<RefFigure> figs_;
    double dt_ref_ = 0.02;
    double tau_ = 0;
    bool finished_ = false;
    double xtrack_ = 0;
    bool taking_off_ = false;
    double nose_ = 0;            // the nose angle held through it (rad)
    double i_ele_ = 0, i_rud_ = 0, i_ail_ = 0, i_thr_ = 0;
    Controls hand_;              // where the sticks are
    double thr_v_ = 0;           // how fast the throttle is moving (1/s)
    bool grab_ = true;
    double since_ = 10;          // time since the last open-loop manoeuvre (s)
    double ease_time_ = 1;
    Vec3 slip_;
    int mode_ = Track;
    double mode_t_ = 0;          // time in the manoeuvre
    double win_end_ = 0;         // reference time where it ends
    double done_until_ = -1;
    double tau_max_ = 0;
    bool reacquire_ = false;
    double against_t_ = 0;       // time spent flying against the path
    double hold_t_ = 0;
    Vec3 offset_;
    bool mode_was_spin_ = false;
    double turned_ = 0;
    double dir_ = 1, dir2_ = 1;  // directions (snap/spin; second spin segment)
    double pull_ = 1;            // a snap: 1 pulled, -1 pushed
    double rate_ = 0;            // its roll rate when it is let go (rad/s)
    double seg_turns_ = 2, seg2_turns_ = 0;
    double heading_ = 0;         // which way it faces in a spin (rad)
    int stage_ = 0;
    double over_t_ = 0;          // time since a spin's rudder went over (s)
    Vec3 wind_;
    Vec3 pivot_normal_, pivot_side_;
};
}  // namespace f3a

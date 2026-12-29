#include "f3a/autopilot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace f3a {
namespace {
constexpr double kTwoPi = 2 * kPi;
const Vec3 kGravity{0, 0, kG};

double sgn(double v) { return v < 0 ? -1.0 : 1.0; }

Vec3 project_perp(const Vec3& v, const Vec3& axis) { return v - axis * dot(v, axis); }
}

bool Autopilot::load(const std::string& path, std::string* error) {
    std::ifstream file(path);
    std::stringstream text;
    if (file) text << file.rdbuf();
    std::string why = "cannot open";
    if (file && parse(text.str(), &why)) return true;
    if (error) *error = path + ": " + why;
    return false;
}

bool Autopilot::parse(const std::string& text, std::string* error) {
    std::istringstream in(text);
    ref_.clear();
    figs_.clear();
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        if (line[0] == '#') {
            RefFigure f;
            char name[256] = {0};
            if (std::sscanf(line.c_str(), "# figure %d %lf %lf %255[^\n]", &f.number, &f.t0, &f.t1, name) == 4) {
                f.name = name;
                figs_.push_back(f);
            }
            continue;
        }
        RefSample s;
        double v[17];
        std::stringstream ss(line);
        std::string cell;
        int n = 0;
        while (n < 17 && std::getline(ss, cell, ',')) v[n++] = std::atof(cell.c_str());
        if (n < 17) continue;
        s.t = v[0];
        s.pos = {v[1], v[2], v[3]};
        s.att = Quat{v[4], v[5], v[6], v[7]};
        s.vel = {v[8], v[9], v[10]};
        s.speed = v[11];
        s.rates = {v[12], v[13], v[14]};
        s.figure = static_cast<int>(v[15]);
        s.kind = static_cast<int>(v[16]);
        ref_.push_back(s);
    }
    if (ref_.size() < 2) {
        if (error) *error = "no samples";
        ref_.clear();
        return false;
    }
    dt_ref_ = ref_[1].t - ref_[0].t;
    return true;
}

RefSample Autopilot::sample(double t) const {
    double f = std::clamp(t / dt_ref_, 0.0, static_cast<double>(ref_.size() - 1));
    size_t i = std::min(static_cast<size_t>(f), ref_.size() - 2);
    double u = f - i;
    const RefSample& a = ref_[i];
    const RefSample& b = ref_[i + 1];
    RefSample s = a;
    s.t = t;
    s.pos = lerp(a.pos, b.pos, u);
    s.vel = lerp(a.vel, b.vel, u);
    s.speed = a.speed + (b.speed - a.speed) * u;
    s.rates = lerp(a.rates, b.rates, u);
    s.att = Quat::slerp(a.att, b.att, u);
    return s;
}

Vec3 Autopilot::curvature(double t) const {
    const double h = 0.1;
    RefSample a = sample(t - h), b = sample(t + h);
    if (a.speed < 3.0 || b.speed < 3.0) return {};
    Vec3 ta = a.vel / a.speed, tb = b.vel / b.speed;
    double ds = 0.5 * (a.speed + b.speed) * 2 * h;
    return (tb - ta) / ds;
}

double Autopilot::nearest(const Vec3& p, const Vec3& v, double lo, double hi) const {
    lo = std::max(lo, 0.0);
    hi = std::min(hi, ref_.back().t);
    const double speed = norm(v);
    double best_t = lo, best = 1e18;
    for (double t = lo; t <= hi; t += dt_ref_) {
        RefSample s = sample(t);
        double d2 = dot(s.pos - p, s.pos - p);
        if (speed > 2.0 && s.speed > 2.0) {
            double misalign = 20.0 * (1.0 - dot(v, s.vel) / (speed * s.speed));
            d2 += misalign * misalign;
        }
        if (d2 < best) { best = d2; best_t = t; }
    }
    RefSample s = sample(best_t);
    if (s.speed > 0.5) best_t += dot(p - s.pos, s.vel / s.speed) / s.speed;
    return std::clamp(best_t, lo, hi);
}

void Autopilot::start(Simulator& sim, double t) {
    learn(sim.aircraft());
    tau_ = std::clamp(t, 0.0, ref_.back().t);
    RefSample r = sample(tau_);
    if (r.kind == Ground) {
        sim.reset_on_ground(r.pos.y, std::atan2(r.vel.y, r.vel.x));
        if (r.speed < 0.5) sim.reset_on_ground(r.pos.y, deg(90));
    } else {
        sim.reset_in_air(r.pos, deg(90), std::max(r.speed, 10.0));
        RigidState& st = sim.mutable_state();
        st.att = r.att;
        st.vel = r.vel;
    }
    i_ele_ = i_rud_ = i_ail_ = i_thr_ = 0;
    mode_ = Track;
    offset_ = {};
    wind_ = {};
    done_until_ = -1;
    tau_max_ = tau_;
    finished_ = false;
    grab_ = true;
    since_ = 10;
    slip_ = {};
    taking_off_ = r.kind == Ground && tau_ < ref_.back().t * 0.5;
    nose_ = sim.telemetry().pitch;
    mode_t_ = 0;
}

int Autopilot::figure() const {
    if (ref_.empty()) return 0;
    return sample(tau_).figure;
}

std::string Autopilot::figure_name() const { return figure_name(figure()); }

std::string Autopilot::figure_name(int number) const {
    for (const auto& fg : figs_)
        if (fg.number == number) return fg.name;
    return "";
}

int Autopilot::next_figure() const {
    for (const auto& fg : figs_)
        if (fg.t1 > tau_) return fg.number;
    return 0;
}

const char* Autopilot::phase() const {
    if (finished_) return "landed";
    switch (mode_) {
        case Snap: return "snap";
        case SpinKind: return stage_ < 2 ? "spin" : "spin recovery";
        case StallTurnKind: return "stall turn";
        default: break;
    }
    if (ref_.empty()) return "";
    RefSample r = sample(tau_);
    if (taking_off_) return "take-off";
    if (r.kind == Ground) return "landing";
    return r.figure ? "figure" : "turnaround";
}

Controls Autopilot::update(const Simulator& sim, double dt) { return hands(fly(sim, dt), dt); }

Controls Autopilot::hands(const Controls& want, double dt) {
    if (grab_) { hand_ = want; thr_v_ = 0; grab_ = false; return want; }
    const bool quick = mode_ == Snap || mode_ == SpinKind;
    const double rate = quick ? 9.0 : 4.0, lag = quick ? 0.03 : 0.06;
    auto move = [&](double& now, double to, double most, double tau) {
        now += std::clamp((to - now) * std::min(dt / tau, 1.0), -most * dt, most * dt);
    };
    move(hand_.aileron, want.aileron, rate, lag);
    move(hand_.elevator, want.elevator, rate, lag);
    move(hand_.rudder, want.rudder, rate, lag);
    move(hand_.flap, want.flap, rate, lag);
    const double go = std::clamp((want.throttle - hand_.throttle) / 0.35, -thr_rate, thr_rate);
    thr_v_ += std::clamp(go - thr_v_, -1.2 * dt, 1.2 * dt);
    hand_.throttle = std::clamp(hand_.throttle + thr_v_ * dt, 0.0, 1.0);
    return hand_;
}

Controls Autopilot::fly(const Simulator& sim, double dt) {
    Controls c;
    if (ref_.empty() || finished_) return c;
    const Vec3 felt = sim.telemetry().wind;
    wind_ += (Vec3{felt.x, felt.y, 0} - wind_) * std::min(dt / 1.5, 1.0);
    if (mode_ != Track) return open_loop(sim, dt);

    const RigidState& st = sim.state();
    const Telemetry tel = sim.telemetry();
    RefSample r = sample(tau_);
    const bool landing = r.kind == Ground && tau_ > ref_.back().t * 0.5;
    if (landing || taking_off_) return ground_roll(sim, dt);

    if (r.figure == 0) offset_ = offset_ * std::exp(-dt / 3.0);
    slip_ = slip_ * std::exp(-dt / 2.0);
    tau_ = nearest(st.pos - offset_ - slip_, st.vel, tau_max_ - 0.05, tau_ + (reacquire_ ? 6.0 : 0.5));
    tau_max_ = std::max(tau_max_, tau_);
    reacquire_ = false;
    if (tau_ >= ref_.back().t - 0.05) { finished_ = true; return c; }
    r = sample(tau_);
    r.pos += offset_ + slip_;
    const double V = std::max(norm(st.vel), 3.0);
    const double Va = std::max(tel.airspeed, 6.0);
    const double Vt = std::max(tel.airspeed, 11.0);
    since_ += dt;
    const double x = std::clamp(since_ / ease_time_, 0.0, 1.0), ease = 0.2 + 0.8 * x * x * (3 - 2 * x);
    const bool fresh = tau_ > done_until_;
    bool spin_ahead = r.kind == SpinKind || sample(tau_ + 3.0).kind == SpinKind;
    if (fresh && spin_ahead) {
        double t0 = tau_;
        while (sample(t0).kind != SpinKind && t0 < tau_ + 3.0) t0 += dt_ref_;
        while (t0 > 0 && sample(t0 - dt_ref_).kind == SpinKind) t0 -= dt_ref_;
        if (tau_ > t0 - 1.0) {
            hold_t_ += dt;
            tau_ = t0 - 1.0;
            tau_max_ = std::min(tau_max_, tau_);
            r = sample(tau_);
        }
        if (Va < 12.0 || hold_t_ > 5.0) {
            hold_t_ = 0;
            tau_ = t0;
            begin_open_loop(sim, SpinKind);
            return open_loop(sim, dt);
        }
    }
    if (fresh && r.kind == Snap) {
        begin_open_loop(sim, r.kind);
        return open_loop(sim, dt);
    }
    auto up = [](const RefSample& q) { return q.speed > 0.5 && -q.vel.z > 0.9 * q.speed; };
    double top = tau_;
    while (top < ref_.back().t && sample(top).kind != StallTurnKind && up(sample(top))) top += 0.1;
    const bool st_ahead = sample(top).kind == StallTurnKind;
    const double climb_rate = -st.vel.z;
    if (fresh && st_ahead && (climb_rate < pivot_climb ||
                              (r.kind == StallTurnKind && sample(tau_ + 1.0).kind != StallTurnKind))) {
        tau_ = top;
        begin_open_loop(sim, StallTurnKind);
        return open_loop(sim, dt);
    }

    double tscale = r.speed > 3.0 ? V / r.speed : 1.0;
    if (r.speed > 3.0) {
        double ahead = dot(st.pos - r.pos, r.vel / r.speed);
        if (ahead > 8.0) reacquire_ = true;
        if (ahead > 25.0) {
            tau_ = std::min(tau_ + dt * V / r.speed, ref_.back().t);
            tau_max_ = std::max(tau_max_, tau_);
        }
    }
    against_t_ = dot(st.vel, r.vel) < 0 ? against_t_ + dt : 0.0;
    if (against_t_ > 1.0) reacquire_ = true;
    const bool turn_back = against_t_ > 1.0;
    Vec3 tan = r.speed > 0.5 ? r.vel / r.speed : r.att.rotate({1, 0, 0});
    Vec3 e = project_perp(st.pos - r.pos, tan);
    xtrack_ = norm(e);
    Vec3 v_perp = project_perp(st.vel, tan);
    double v_along = std::max(dot(st.vel, tan), 1.0);
    Vec3 a = curvature(tau_ + lead * tscale) * (v_along * v_along) - e * (k_pos * ease) - v_perp * (k_vel * ease);
    double amax = 6.0 * kG;
    if (norm(a) > amax) a = a * (amax / norm(a));
    Vec3 vhat = st.vel / V;
    Vec3 f = project_perp(a - kGravity - st.att.rotate({tel.accel_body.x, 0, 0}), vhat);
    if (turn_back) f = st.att.rotate({0, 0, -1}) * (3.0 * kG);
    Vec3 fb = st.att.inv_rotate(f);
    const double n_lift = -fb.z, f_side = fb.y;

    Vec3 z_now = normalized(project_perp(st.att.rotate({0, 0, 1}), vhat));
    RefSample soon = sample(tau_ + lead_roll * tscale);
    if (soon.kind != Track) soon = r;
    Vec3 z_ref = normalized(project_perp(soon.att.rotate({0, 0, 1}), vhat));
    double phi_err = std::atan2(dot(cross(z_now, z_ref), vhat), dot(z_now, z_ref));
    double p_cmd = std::clamp(soon.rates.x * tscale + k_roll * ease * phi_err, -12.0, 12.0);
    double p_full = handling_.roll_per_stick * Va;
    i_ail_ = std::clamp(i_ail_ + 0.5 * ease * phi_err * dt, -0.25, 0.25);
    c.aileron = p_cmd / p_full + 0.6 * (p_cmd - st.omega.x) / p_full + i_ail_;

    const double n_meas = -tel.accel_body.z;
    double q_cmd = n_lift / Va;
    i_ele_ = std::clamp(i_ele_ + 8.0 * ease * handling_.ele_per_accel * (n_lift - n_meas) / (Vt * Vt) * dt, -0.4, 0.4);
    c.elevator = handling_.ele_zero_lift + handling_.ele_per_accel * n_lift / (Vt * Vt) + i_ele_ + k_q * (q_cmd - st.omega.y);

    const double side_meas = tel.accel_body.y;
    double r_cmd = r.rates.z * tscale + f_side / Va;
    i_rud_ = std::clamp(i_rud_ + 4.0 * ease * handling_.rud_per_accel * (f_side - side_meas) / (Vt * Vt) * dt, -0.6, 0.6);
    c.rudder = handling_.rud_per_accel * f_side / (Vt * Vt) + i_rud_ + k_r * (r_cmd - st.omega.z);

    double v_err = r.speed - (fresh && st_ahead ? V : Va);
    double climb = 0, parts = 0;
    for (double s = 0; s <= 2.0; s += 0.25) {
        const RefSample next = sample(tau_ + s * thr_lead * tscale);
        if (next.speed > 3.0 && next.kind == Track) climb -= next.vel.z / next.speed, parts += 1;
    }
    climb = parts > 0 ? climb / parts : -vhat.z;
    i_thr_ = std::clamp(i_thr_ + 0.05 * v_err * dt, -0.4, 0.4);
    double floor = r.speed > 20.0 ? idle_up : 0.0;
    c.throttle = std::max(floor, 0.6 + 0.4 * climb + thr_gain * v_err + i_thr_);
    if (fresh && spin_ahead && hold_t_ > 0) c.throttle = 0.0;
    if (fresh && st_ahead && climb_rate < pivot_ease) c.throttle = std::min(c.throttle, pivot_hold);

    c.aileron = std::clamp(c.aileron, -1.0, 1.0);
    c.elevator = std::clamp(c.elevator, -1.0, 1.0);
    c.rudder = std::clamp(c.rudder, -1.0, 1.0);
    c.throttle = std::clamp(c.throttle, 0.0, 1.0);
    return c;
}

static double spin_heading(const Quat& att) {
    const Vec3 f = att.rotate({1, 0, 0}), y = att.rotate({0, 1, 0});
    const Vec3 w = y - (Vec3{0, 0, 1} + f) * (y.z / std::max(1.0 + f.z, 1e-3));
    return std::atan2(w.y, w.x);
}

void Autopilot::begin_open_loop(const Simulator& sim, int kind) {
    mode_ = kind;
    mode_t_ = 0;
    turned_ = 0;
    stage_ = 0;
    double t0 = tau_, t1 = tau_;
    while (t1 < ref_.back().t && sample(t1).kind == kind) t1 += dt_ref_;
    while (t0 > 0 && sample(t0 - dt_ref_).kind == kind) t0 -= dt_ref_;
    win_end_ = t1;
    double sp = 0, sr1 = 0, sr2 = 0;
    double mid = 0.5 * (t0 + t1);
    for (double t = t0; t < t1; t += dt_ref_) {
        RefSample s = sample(t);
        sp += s.rates.x;
        double wz = s.att.rotate(s.rates).z;
        (t < mid ? sr1 : sr2) += wz;
    }
    if (kind == Snap) {
        dir_ = sgn(sp);
        pull_ = sim.state().att.rotate({0, 0, 1}).z < -0.5 ? -1 : 1;
    }
    if (kind == SpinKind) {
        dir_ = sgn(sr1);
        dir2_ = sgn(sr2);
        seg_turns_ = 2;
        seg2_turns_ = dir2_ != dir_ ? 2 : 0;
        heading_ = spin_heading(sim.state().att);
    }
    if (kind == StallTurnKind) {
        RefSample r0 = sample(t0);
        pivot_normal_ = r0.att.rotate({0, 0, 1});
        pivot_side_ = normalized(cross(pivot_normal_, Vec3{0, 0, -1}));
        double r_body = 0;
        for (double t = t0; t < t1; t += dt_ref_) r_body += sample(t).rates.z;
        double into = -dot(wind_, pivot_side_);
        if (std::fabs(into) < 1.0) {
            into = sgn(r_body) * dot(r0.att.rotate({0, 1, 0}), pivot_side_);
            if (std::fabs(hand_.aileron) > 0.15) into = -hand_.aileron * dot(sim.state().att.rotate({0, 1, 0}), pivot_side_);
        }
        pivot_side_ = pivot_side_ * sgn(into);
        dir_ = sgn(dot(sim.state().att.rotate({0, 1, 0}), pivot_side_));
    }
    i_ele_ = i_rud_ = i_ail_ = 0;
}

Controls Autopilot::open_loop(const Simulator& sim, double dt) {
    Controls c;
    const RigidState& st = sim.state();
    mode_t_ += dt;
    Vec3 fwd = st.att.rotate({1, 0, 0});
    double yaw_rate_world = st.att.rotate(st.omega).z;
    auto resume = [&] {
        tau_ = std::max(tau_, win_end_);
        if (mode_was_spin_) {
            offset_ = st.pos - sample(tau_).pos;
            offset_.z = 0;
        } else {
            const RefSample r = sample(tau_);
            const Vec3 along = r.speed > 0.5 ? r.vel / r.speed : r.att.rotate({1, 0, 0});
            const bool snap = mode_ == Snap;
            Vec3 off = project_perp(st.pos + st.vel * (snap ? 0.5 : 0.0) - r.pos - offset_, along);
            if (norm(off) > 6.0) off = off * (6.0 / norm(off));
            (snap ? offset_ : slip_) += off;
        }
        ease_time_ = mode_ == StallTurnKind ? 2.0 : 1.2;
        tau_max_ = std::max(tau_max_, tau_);
        done_until_ = win_end_;
        reacquire_ = true;
        since_ = 0;
        i_ele_ = i_rud_ = i_ail_ = 0;
        mode_ = Track;
    };

    mode_was_spin_ = mode_ == SpinKind;
    switch (mode_) {
        case Snap: {
            turned_ += st.omega.x * dt;
            const Vec3 z = st.att.rotate({0, 0, 1}), end = normalized(project_perp(sample(win_end_).att.rotate({0, 0, 1}), fwd));
            double left = dir_ * std::atan2(dot(cross(z, end), fwd), dot(z, end));
            if (std::fabs(turned_) < kPi || left < -1.0) left += kTwoPi;
            if (stage_ == 0) {
                c.elevator = handling_.ele_zero_lift + 0.30 * pull_;
                if (mode_t_ >= (pull_ < 0 ? snap_lead : 0.0)) {
                    c.rudder = dir_ * pull_;
                    c.aileron = 0.9 * dir_;
                }
                if (left < snap_out) { stage_ = 1; mode_t_ = 0; rate_ = std::fabs(st.omega.x); }
            } else {
                const double x = std::clamp(left / snap_out, 0.0, 1.0), off = std::max(1.0 - mode_t_ / 0.2, 0.0);
                const double p_want = dir_ * rate_ * x * (2 - x);
                const double Va = std::max(sim.telemetry().airspeed, 10.0);
                const double hold = kG * st.att.rotate({0, 0, 1}).z;
                c.aileron = (p_want + 0.6 * (p_want - st.omega.x)) / (handling_.roll_per_stick * Va);
                c.rudder = 0.8 * off * dir_ * pull_;
                c.elevator = handling_.ele_zero_lift + handling_.ele_per_accel * hold / (Va * Va);
                if (left < deg(3) || mode_t_ > 1.0) resume();
            }
            c.throttle = hand_.throttle;
            if (mode_t_ > 3.0) resume();
            break;
        }
        case SpinKind: {
            c.throttle = 0.0;
            const double h = spin_heading(st.att);
            turned_ += dir_ * std::remainder(h - heading_, kTwoPi);
            heading_ = h;
            if (stage_ == 0) {
                c.elevator = 1.0;
                c.rudder = dir_;
                if (turned_ > seg_turns_ * kTwoPi - (seg2_turns_ > 0 ? spin_reverse_lead : spin_stop_lead)) {
                    stage_ = seg2_turns_ > 0 ? 1 : 2;
                    over_t_ = 0;
                }
            } else if (stage_ == 1) {
                over_t_ += dt;
                c.elevator = 1.0;
                c.rudder = dir2_;
                c.aileron = over_t_ < 0.35 ? spin_reverse_aileron * dir2_ : 0.0;
                if (turned_ < (seg_turns_ - seg2_turns_) * kTwoPi + spin_stop_lead) stage_ = 2;
            } else {
                double d = seg2_turns_ > 0 ? dir2_ : dir_;
                c.rudder = -d * std::clamp(0.5 * d * yaw_rate_world, 0.0, 1.0);
                c.aileron = std::clamp(-0.12 * st.omega.x, -0.4, 0.4);
                c.elevator = -0.1;
                if (norm(st.omega) < 0.8 && fwd.z > 0.7) resume();
            }
            if (mode_t_ > 20.0) resume();
            break;
        }
        case StallTurnKind: {
            const Vec3 want = normalized(Vec3{-wind_.x, -wind_.y, std::max(st.vel.z, 0.0) + pivot_ahead});
            auto over = [&](const Vec3& n) {
                double a = std::atan2(dot(n, pivot_side_), -n.z);
                return a < -0.5 * kPi ? a + kTwoPi : a;
            };
            const double left = over(want) - over(fwd), rate = dir_ * st.omega.z;
            const double out = dot(fwd - want, pivot_normal_);
            const Vec3 z = st.att.rotate({0, 0, 1});
            const double tilt = std::atan2(dot(cross(z, pivot_normal_), fwd), dot(z, pivot_normal_));
            const double pace = std::clamp(2.5 * left, -deg(60), deg(150));
            c.rudder = dir_ * (0.6 * pace / deg(150) + 1.0 * (pace - rate));
            c.elevator = 1.5 * out - 0.2 * st.omega.y;
            c.aileron = 3.0 * tilt - 0.35 * st.omega.x;
            c.throttle = fwd.z < 0 ? pivot_hold : pivot_thr;
            if (left < deg(5) && std::fabs(rate) < deg(25)) stage_ = 1;
            if (stage_ == 1 && sim.telemetry().airspeed > pivot_fly) resume();
            if (mode_t_ > 5.0) resume();
            break;
        }
        default:
            resume();
    }
    if (mode_ == Snap || mode_ == SpinKind) c.flap = c.elevator;
    c.aileron = std::clamp(c.aileron, -1.0, 1.0);
    c.elevator = std::clamp(c.elevator, -1.0, 1.0);
    c.rudder = std::clamp(c.rudder, -1.0, 1.0);
    c.throttle = std::clamp(c.throttle, 0.0, 1.0);
    return c;
}

Controls Autopilot::ground_roll(const Simulator& sim, double dt) {
    Controls c;
    const RigidState& st = sim.state();
    const Telemetry tel = sim.telemetry();
    const bool takeoff = taking_off_;
    double hdg = std::atan2(st.att.rotate({1, 0, 0}).y, st.att.rotate({1, 0, 0}).x);
    RefSample r = sample(tau_);
    double want = r.speed > 0.5 ? std::atan2(r.vel.y, r.vel.x) : hdg;
    const double off = dot(st.pos - r.pos, Vec3{-std::sin(want), std::cos(want), 0});
    double herr = wrap_pi(want - std::clamp(0.08 * off, -0.3, 0.3) - hdg);
    i_rud_ = std::clamp(i_rud_ + 1.0 * herr * dt, -0.5, 0.5);
    const double slow = std::pow(15.0 / std::max(tel.airspeed, 5.0), 2.0);
    c.rudder = std::clamp(2.0 * herr + i_rud_ - 0.4 * st.omega.z, -1.0, 1.0);
    c.aileron = std::clamp((-2.0 * tel.roll - 0.2 * st.omega.x) * std::max(1.0, slow), -1.0, 1.0);
    if (takeoff) {
        while (sample(tau_).speed < 0.5 && tau_ < ref_.back().t * 0.5) tau_ += dt_ref_;
        tau_max_ = std::max(tau_max_, tau_);
        mode_t_ += dt;
        const double go = std::min(mode_t_ / 1.5, 1.0);
        const double v_want = go * std::max(sample(tau_ + 0.6).speed, 1.0), v_err = v_want - norm(st.vel);
        i_thr_ = std::clamp(i_thr_ + 0.08 * v_err * dt, -0.2, 0.4);
        c.throttle = std::clamp(0.30 * go + 0.10 * v_err + i_thr_, 0.0, 0.9);
        if (tel.airspeed > 14.0) nose_ = std::min(nose_ + deg(3.5) * dt, deg(11.5));
        const double Va = std::max(tel.airspeed, 8.0), lift = std::clamp((tel.airspeed - 11.0) / 3.0, 0.0, 1.0);
        const double level = handling_.ele_zero_lift + handling_.ele_per_accel * kG / (Va * Va);
        c.elevator = lift * std::clamp(level + 1.0 * (nose_ - tel.pitch) - 0.3 * st.omega.y, -0.3, 0.3);
        tau_ = nearest(st.pos, st.vel, tau_max_ - 0.05, tau_ + 0.5);
        tau_max_ = std::max(tau_max_, tau_);
        if (st.pos.z < -6.0) {
            taking_off_ = false;
            mode_t_ = 0;
            while (sample(tau_).kind == Ground && tau_ < ref_.back().t) tau_ += dt_ref_;
            const RefSample q = sample(tau_);
            slip_ = project_perp(st.pos - q.pos, q.vel / std::max(q.speed, 0.5));
            i_thr_ = std::clamp(c.throttle - (0.6 - 0.4 * st.vel.z / Va + thr_gain * (q.speed - Va)), -0.4, 0.4);
        }
    } else {
        c.throttle = 0.0;
        if (!tel.on_ground && st.pos.z < -0.6)
            c.elevator = std::clamp(0.6 * (deg(4) - tel.pitch) - 0.1 * st.omega.y, -0.3, 0.3);
        else
            c.elevator = tel.airspeed > 6.0 ? -0.05 : 0.3;
        if (norm(st.vel) < 1.0) finished_ = true;
    }
    (void)dt;
    return c;
}
}

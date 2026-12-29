// Flies scripted manoeuvres without graphics and prints the numbers
#include <cstdio>
#include <functional>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <string>

#include "../tools/airplanes.hpp"
#include "f3a/autopilot.hpp"
#include "f3a/scenarios.hpp"

using namespace f3a;

namespace {
std::string csv_dir;

StepHook recorder_hook(TelemetryRecorder& rec, Simulator& sim, const std::string& name) {
    if (csv_dir.empty()) return {};
    std::string path = csv_dir + "/" + name + ".csv";
    if (!rec.open(path, sim.aircraft().name)) {
        std::fprintf(stderr, "cannot write %s\n", path.c_str());
        return {};
    }
    std::printf("  recording -> %s\n", path.c_str());
    return [&rec](const Simulator& s) { rec.sample(s); };
}

Controls hold_vertical(const Simulator& sim, int dir, double throttle) {
    const RigidState& st = sim.state();
    const Vec3 to = st.att.inv_rotate(Vec3{0, 0, -1.0 * dir});
    Controls c;
    c.throttle = throttle;
    c.elevator = std::clamp(-3.0 * to.z - 0.3 * st.omega.y, -1.0, 1.0);
    c.rudder = std::clamp(3.0 * to.y - 0.3 * st.omega.z, -1.0, 1.0);
    c.aileron = std::clamp(-0.2 * st.omega.x, -1.0, 1.0);
    return c;
}

void perf() {
    std::printf("== performance ==\n");
    Controls c;
    c.throttle = 1.0;
    double rpm = 0, thrust = 0;
    {
        Simulator t(airplane());
        t.set_controls(c);
        for (int i = 0; i < 3000; ++i) {
            Vec3 pos = t.state().pos;
            t.step(t.fixed_dt);
            t.mutable_state().pos = pos;
            t.mutable_state().vel = {};
            t.mutable_state().omega = {};
        }
        rpm = t.telemetry().rpm;
        thrust = t.telemetry().thrust;
    }
    std::printf("  static thrust %.1f N (%.2f kgf, T/W %.2f) at %.0f rpm\n", thrust, thrust / kG,
                thrust / (kG * airplane().mass), rpm);

    for (double v : {16.0, 20.0, 22.0, 25.0, 30.0}) {
        Simulator l(airplane());
        l.reset_in_air({150, -100, -60}, deg(90), v);
        LevelResult r = run_level(l, v, 12.0);
        std::printf("  level %4.1f m/s: throttle %.2f  alpha %5.2f deg  elevator %+.3f  alt err %.2f m\n",
                    r.airspeed, r.throttle, r.alpha, r.elevator, r.alt_error);
    }

    Simulator up(airplane());
    up.reset_in_air({150, 0, -50}, deg(90), 20);
    RigidState& st = up.mutable_state();
    st.att = Quat::from_euler(0, deg(90), deg(90));
    st.vel = {0, 0, -20};
    st.prop_omega = 335;
    for (int i = 0; i < 8000; ++i) {
        up.set_controls(hold_vertical(up, +1, 1.0));
        up.step(up.fixed_dt);
    }
    std::printf("  vertical climb at full throttle (after 8 s): %.1f m/s, %.0f rpm\n",
                -up.state().vel.z, up.telemetry().rpm);
}

void level() {
    std::printf("== level flight trim ==\n");
    Simulator sim(airplane());
    sim.reset_in_air({150, -150, -60}, deg(90), 22);
    TelemetryRecorder rec;
    auto hook = recorder_hook(rec, sim, "level");
    LevelResult r = run_level(sim, 22, 15, hook);
    std::printf("  22 m/s: throttle %.2f alpha %.2f deg elevator %+.3f alt err %.2f m\n", r.throttle,
                r.alpha, r.elevator, r.alt_error);
}

void snap() {
    std::printf("== snaps (elevator 30%% past zero lift, rudder 100%%, aileron 90%%, held 1.3 s) ==\n");
    struct Case { const char* name; double speed; int dir, sign; double aileron; };
    const Case cases[] = {
        {"snap_pos_right_22", 22, +1, +1, 0.9},
        {"snap_pos_left_22", 22, -1, +1, 0.9},
        {"snap_neg_right_22", 22, +1, -1, 0.9},
        {"snap_neg_left_22", 22, -1, -1, 0.9},
        {"snap_pos_right_18", 18, +1, +1, 0.9},
        {"snap_pos_right_26", 26, +1, +1, 0.9},
        {"snap_pos_right_30", 30, +1, +1, 0.9},
        {"snap_pos_noail_22", 22, +1, +1, 0.0},
        {"snap_pos_right_34", 34, +1, +1, 0.9},
    };
    const double hold = 1.3;
    for (const auto& k : cases) {
        Simulator sim(airplane());
        TelemetryRecorder rec;
        auto hook = recorder_hook(rec, sim, k.name);
        SnapInput in;
        in.aileron = k.aileron;
        SnapResult r = run_snap(sim, k.speed, hold, k.dir, k.sign, hook, in);
        std::printf("  %-19s 360 in %5.2f s  peak %4.0f deg/s  %+5.0f deg in %.1f s  stall %.2f"
                    "  alpha max %4.1f  %3.1f g  speed %4.1f->%4.1f  stop %.2f s  overshoot %+4.0f deg  swing %4.1f\n",
                    k.name, r.time_360, r.peak_roll_rate, r.rotation, hold, r.peak_stall, r.peak_alpha,
                    r.peak_load, r.entry_speed, r.exit_speed, r.time_to_stop, r.overshoot, r.swing);
    }
}

void spin() {
    std::printf("== spins (idle, full rudder; recovery: neutral sticks, or opposite rudder + 30%% forward elevator) ==\n");
    struct Case { const char* name; int dir; double elevator, aileron; bool opposite; };
    const Case cases[] = {
        {"spin_right", +1, 1, 0.0, false},
        {"spin_left", -1, 1, 0.0, false},
        {"spin_right_opp_rudder", +1, 1, 0.0, true},
        {"spin_right_ail_in", +1, 1, 0.5, false},
        {"spin_right_ail_out", +1, 1, -0.5, false},
        {"spin_inverted_right", +1, -1, 0.0, false},
    };
    for (const auto& k : cases) {
        Simulator sim(airplane());
        TelemetryRecorder rec;
        auto hook = recorder_hook(rec, sim, k.name);
        SpinInput in;
        in.elevator = k.elevator;
        in.aileron = k.aileron;
        if (k.opposite) { in.recovery_rudder = -1; in.recovery_elevator = -0.3 * k.elevator; }
        SpinResult r = run_spin(sim, 8.0, k.dir, hook, in);
        std::printf("  %-22s %4.0f deg/s (%.2f rps)  sink %4.1f m/s  airspeed %4.1f m/s  alpha %5.1f deg"
                    "  nose %4.0f deg  %4.1f m/turn  stall %.2f (inner %.2f) | recovery %s %.2f turns %.2f s\n",
                    k.name, r.turn_rate, r.turn_rate / 360, r.sink_rate, r.airspeed, r.alpha, r.nose, r.fall_per_turn, r.stall,
                    r.stall_inner, r.recovered ? "yes" : "NO", r.recovery_turns, r.recovery_time);
    }
}

Aircraft g_ac = airplane();

struct Drift {
    double up = 0, side = 0, roll = 0;
};

Drift hands_off(double roll, double pitch, double v, Controls c, double t0, double window,
                const std::function<void(Simulator&, Controls&)>& pilot = {}) {
    Simulator sim(g_ac);
    sim.reset_in_air({150, -150, -150}, deg(90), v);
    RigidState& st = sim.mutable_state();
    st.att = Quat::from_euler(roll, pitch, deg(90));
    st.vel = st.att.rotate(Vec3{1, 0, 0}) * v;
    st.prop_omega = 335;
    const double dt = sim.fixed_dt;
    Vec3 v0, up0, side0;
    double roll_acc = 0;
    int n0 = static_cast<int>(t0 / dt), n1 = static_cast<int>((t0 + window) / dt);
    for (int i = 0; i < n1; ++i) {
        Controls ci = c;
        if (pilot) pilot(sim, ci);
        sim.set_controls(ci);
        sim.step(dt);
        if (i == n0) {
            v0 = normalized(sim.state().vel);
            up0 = sim.state().att.rotate(Vec3{0, 0, -1});
            side0 = sim.state().att.rotate(Vec3{0, 1, 0});
        }
        if (i > n0) roll_acc += sim.state().omega.x * dt;
    }
    Vec3 v1 = normalized(sim.state().vel);
    Drift d;
    d.up = to_deg(std::asin(std::clamp(dot(v1 - v0 * dot(v1, v0), up0), -1.0, 1.0)));
    d.side = to_deg(std::asin(std::clamp(dot(v1 - v0 * dot(v1, v0), side0), -1.0, 1.0)));
    d.roll = to_deg(roll_acc);
    return d;
}

LevelResult hold_level(double v, int sign, double seconds = 14.0) {
    Simulator sim(g_ac);
    sim.reset_in_air({150, -150, -150}, deg(90), v);
    RigidState& st = sim.mutable_state();
    st.att = Quat::from_euler(sign > 0 ? 0.0 : kPi, deg(sign > 0 ? 2.0 : -2.0), deg(90));
    st.vel = Vec3{0, v, 0};
    const double dt = sim.fixed_dt;
    double ie = 0, is = 0, alt0 = 150;
    LevelResult r;
    int n = 0, steps = static_cast<int>(seconds / dt);
    for (int i = 0; i < steps; ++i) {
        Telemetry t = sim.telemetry();
        double alt = -t.pos.z, climb = -t.vel.z;
        double gerr = 0.02 * (alt0 - alt) - 0.08 * climb;
        ie = std::clamp(ie + sign * 0.6 * gerr * dt, -0.6, 0.6);
        Controls c;
        c.elevator = std::clamp(ie + sign * 1.5 * gerr - 0.3 * t.omega.y, -1.0, 1.0);
        double target_roll = sign > 0 ? 0.0 : kPi;
        c.aileron = std::clamp(2.5 * wrap_pi(target_roll - t.roll) - 0.2 * t.omega.x, -1.0, 1.0);
        c.rudder = std::clamp(2.0 * t.beta - 0.3 * t.omega.z, -1.0, 1.0);
        double se = v - t.airspeed;
        is = std::clamp(is + 0.05 * se * dt, -0.5, 0.5);
        c.throttle = std::clamp(0.45 + 0.08 * se + is, 0.0, 1.0);
        sim.set_controls(c);
        sim.step(dt);
        if (i > steps - static_cast<int>(3.0 / dt)) {
            r.elevator += c.elevator;
            r.throttle += c.throttle;
            r.alpha += to_deg(t.alpha);
            r.alt_error += std::fabs(alt0 - alt);
            r.airspeed += t.airspeed;
            ++n;
        }
    }
    r.elevator /= n; r.throttle /= n; r.alpha /= n; r.alt_error /= n; r.airspeed /= n;
    return r;
}

Drift knife_edge(int side, double elevator, double& rudder_avg, double mix_ail = 0, double mix_ele = 0) {
    Controls c;
    c.elevator = elevator;
    c.throttle = 0.75;
    double rud_sum = 0, ir = 0;
    int rn = 0;
    auto ke = [&](Simulator& s, Controls& ci) {
        Telemetry t = s.telemetry();
        double climb = -t.vel.z;
        double k = side > 0 ? -1.0 : 1.0;
        ir = std::clamp(ir - k * 0.8 * climb * s.fixed_dt, -1.0, 1.0);
        ci.rudder = std::clamp(ir - k * 0.6 * climb - 0.3 * t.omega.z, -1.0, 1.0);
        ci.aileron = mix_ail * ci.rudder;
        ci.elevator = elevator + mix_ele * std::fabs(ci.rudder);
        rud_sum += ci.rudder;
        ++rn;
    };
    Drift d = hands_off(side * kPi / 2, deg(3), 24, c, 1.5, 2.0, ke);
    rudder_avg = rud_sum / std::max(rn, 1);
    return d;
}

void trim() {
    std::printf("== trim profile (hands-off, elevator at the 22 m/s level trim) ==\n");
    const Aircraft ac = airplane();
    LevelResult up = hold_level(22, +1), inv = hold_level(22, -1);
    std::printf("  level 22 m/s upright : elevator %+.3f  throttle %.2f  alpha %+.2f deg  (alt err %.2f m)\n",
                up.elevator, up.throttle, up.alpha, up.alt_error);
    std::printf("  level 22 m/s inverted: elevator %+.3f  throttle %.2f  alpha %+.2f deg  (alt err %.2f m)\n",
                inv.elevator, inv.throttle, inv.alpha, inv.alt_error);
    for (double v : {16.0, 30.0}) {
        LevelResult u = hold_level(v, +1), i = hold_level(v, -1);
        std::printf("  level %2.0f m/s: elevator upright %+.3f  inverted %+.3f\n", v, u.elevator, i.elevator);
    }

    Controls c;
    c.elevator = up.elevator;
    const double W = 2.0;
    auto show = [](const char* name, const Drift& d) {
        std::printf("  %-34s path %+6.1f deg canopy  %+6.1f deg right  roll %+6.1f deg\n", name,
                    d.up, d.side, d.roll);
    };
    c.throttle = up.throttle;
    show("level release (2 s)", hands_off(0, deg(up.alpha), 22, c, 0.3, W));
    c.throttle = 1.0;
    show("up-line, full throttle, 22 m/s", hands_off(0, deg(90), 22, c, 0.3, W));
    c.throttle = 0.0;
    show("down-line, idle, 15 m/s", hands_off(0, deg(-90), 15, c, 0.3, W));
    show("45 down-line upright, idle", hands_off(0, deg(-45), 18, c, 0.3, W));
    show("45 down-line inverted, idle", hands_off(kPi, deg(-45), 18, c, 0.3, W));
    c.throttle = up.throttle;
    show("45 up-line upright, cruise", hands_off(0, deg(45), 22, c, 0.3, W));
    show("45 up-line inverted, cruise", hands_off(kPi, deg(45), 22, c, 0.3, W));

    for (int side : {-1, +1}) {
        double rud = 0;
        Drift d = knife_edge(side, c.elevator, rud);
        char name[64];
        std::snprintf(name, sizeof name, "%s knife-edge 24 m/s (rudder %+.2f)", side < 0 ? "left " : "right", rud);
        show(name, d);
    }

    for (double thr : {0.0, 1.0}) {
        Controls cc = c;
        cc.throttle = up.throttle;
        auto step = [&, thr](Simulator& s, Controls& ci) {
            if (s.telemetry().time > 0.5) ci.throttle = thr;
        };
        Drift d = hands_off(0, deg(up.alpha), 22, cc, 0.5, 1.0, step);
        std::printf("  throttle %s -> %.0f%% (1 s)           path %+6.1f deg canopy  roll %+6.1f deg\n",
                    thr > 0 ? "up  " : "chop", thr * 100, d.up, d.roll);
    }
    (void)ac;
}

void trimscan() {
    std::printf("== CG scan (dx > 0: CG aft of the published 225 mm) ==\n");
    for (double dx : {-0.03, 0.0, 0.03, 0.06, 0.09, 0.12}) {
        g_ac = airplane();
        shift_cg(g_ac, dx);
        LevelResult u = hold_level(22, +1), i = hold_level(22, -1);
        Controls c;
        c.elevator = u.elevator;
        c.throttle = 1.0;
        Drift up = hands_off(0, deg(90), 22, c, 0.3, 2.0);
        c.throttle = 0.0;
        Drift dn = hands_off(0, deg(-90), 15, c, 0.3, 2.0);
        double mac_pct = (0.225 + dx - 0.092) / 0.347 * 100;
        std::printf("  dx %+5.0f mm (CG %4.1f%% MAC): elevator up %+.3f inv %+.3f (sum %+.3f, diff %.3f)  up-line %+5.1f  down-line %+5.1f\n",
                    dx * 1000, mac_pct, u.elevator, i.elevator, u.elevator + i.elevator,
                    u.elevator - i.elevator, up.up, dn.up);
    }
    g_ac = airplane();
}

void cgsweep() {
    std::printf("== CG sweep (mm aft of the default balance point) ==\n");
    for (double dx : {-0.030, -0.015, 0.0, 0.015, 0.030}) {
        g_ac = airplane();
        shift_cg(g_ac, dx);
        LevelResult u = hold_level(22, +1), i = hold_level(22, -1);
        double rud = 0;
        Drift ke = knife_edge(+1, u.elevator, rud);
        Controls c;
        c.elevator = u.elevator;
        c.throttle = 0.0;
        Drift dn = hands_off(0, deg(-90), 15, c, 0.3, 2.0);
        std::printf("  %+4.0f mm: elevator up %+.3f inv %+.3f (margin diff %.3f)  down-line %+5.1f  "
                    "knife-edge pitch %+5.1f roll %+5.1f (rudder %+.2f)\n",
                    dx * 1000, u.elevator, i.elevator, u.elevator - i.elevator, dn.up, ke.up, ke.roll, rud);
    }
    g_ac = airplane();
}

void motor() {
    std::printf("== motor / ESC ==\n");
    for (EscMode mode : {EscMode::Throttle, EscMode::Governor}) {
        g_ac = airplane();
        g_ac.propulsion.esc_mode = mode;
        const char* name = mode == EscMode::Governor ? "governor" : "throttle";
        const double cruise = mode == EscMode::Governor ? 3200.0 / 4300.0 : 0.64;
        const double idle = mode == EscMode::Governor ? 1400.0 / 4300.0 : 1400.0 / 5200.0;
        {
            Simulator s(g_ac);
            Controls c; c.throttle = 1; s.set_controls(c);
            for (int i = 0; i < 4000; ++i) {
                Vec3 p = s.state().pos; s.step(s.fixed_dt);
                s.mutable_state().pos = p; s.mutable_state().vel = {}; s.mutable_state().omega = {};
            }
            std::printf("  %-8s static full: %4.0f rpm  %.1f kgf\n", name, s.telemetry().rpm, s.telemetry().thrust / kG);
        }
        for (int dir : {+1, -1}) {
            Simulator s(g_ac);
            s.reset_in_air({150, -100, -150}, deg(90), dir > 0 ? 22 : 15);
            RigidState& st = s.mutable_state();
            st.att = Quat::from_euler(0, deg(90 * dir), deg(90));
            st.vel = st.att.rotate(Vec3{1, 0, 0}) * (dir > 0 ? 22.0 : 15.0);
            Controls c; c.throttle = dir > 0 ? cruise : idle; s.set_controls(c);
            double rpm_min = 1e9, rpm_max = 0;
            for (int i = 0; i < 4000; ++i) {
                s.set_controls(hold_vertical(s, dir, c.throttle));
                s.step(s.fixed_dt);
                if (i > 500) { rpm_min = std::min(rpm_min, s.telemetry().rpm); rpm_max = std::max(rpm_max, s.telemetry().rpm); }
            }
            std::printf("  %-8s %s stick %.2f: after 4 s %5.1f m/s, rpm %4.0f..%4.0f\n", name,
                        dir > 0 ? "up-line   cruise" : "down-line idle  ", c.throttle, norm(s.state().vel), rpm_min, rpm_max);
        }
    }
    g_ac = airplane();
}

void compare() {
    std::printf("== compare with the flight log ==\n");
    g_ac = airplane();
    for (double v : {20.0, 28.0}) {
        Simulator s(g_ac);
        s.reset_in_air({150, -100, -150}, deg(90), v);
        LevelResult lv;
        Controls c; c.throttle = 0.7;
        for (int i = 0; i < 300; ++i) { s.set_controls(c); s.step(s.fixed_dt); }
        c.aileron = 1.0;
        double t63 = -1, peak = 0;
        std::vector<double> p;
        for (int i = 0; i < 1000; ++i) { s.set_controls(c); s.step(s.fixed_dt); p.push_back(s.state().omega.x); }
        double ss = 0; for (int i = 700; i < 1000; ++i) ss += p[i]; ss /= 300;
        for (int i = 0; i < 1000; ++i) if (t63 < 0 && p[i] > 0.63 * ss) t63 = (i + 1) * s.fixed_dt;
        for (double x : p) peak = std::max(peak, x);
        std::printf("  full aileron at %2.0f m/s: steady %4.0f deg/s, 63%% in %.3f s (servo travel included)\n",
                    v, to_deg(ss), t63);
    }
    for (EscMode mode : {EscMode::Governor, EscMode::Throttle}) {
        Aircraft ac = g_ac;
        ac.propulsion.esc_mode = mode;
        for (int dir : {+1, -1}) {
            double v0 = dir > 0 ? 28.0 : 12.0;
            double stick = dir > 0 ? (mode == EscMode::Governor ? 0.95 : 0.95)
                                   : (mode == EscMode::Governor ? 1400.0 / 4300.0 : 0.44);
            Simulator s(ac);
            s.reset_in_air({150, -100, -250}, deg(90), v0);
            RigidState& st = s.mutable_state();
            st.att = Quat::from_euler(0, deg(90 * dir), deg(90));
            st.vel = st.att.rotate(Vec3{1, 0, 0}) * v0;
            std::printf("  %-8s %s stick %.2f, speed:", mode == EscMode::Governor ? "governor" : "throttle",
                        dir > 0 ? "up-line  " : "down-line", stick);
            for (int i = 1; i <= 8000; ++i) {
                s.set_controls(hold_vertical(s, dir, stick));
                s.step(s.fixed_dt);
                if (i % 1000 == 0) std::printf(" %4.1f", norm(s.state().vel));
            }
            std::printf("  (rpm %.0f)\n", s.telemetry().rpm);
        }
    }
}

void autofly(double t_start, const char* track_csv) {
    Autopilot ap;
    std::string err;
    if (!ap.load(F3A_SOURCE_DIR "/godot/sequences/p27.ref", &err)) { std::printf("%s\n", err.c_str()); return; }
    Aircraft ac = airplane();
    ac.propulsion.esc_mode = EscMode::Governor;
    Environment env;
    if (const char* w = std::getenv("F3A_WIND")) {
        env.wind_speed = std::atof(w);
        env.wind_from = deg(-80);
        env.turbulence = 1.0;
        env.gustiness = 0.5;
    }
    Simulator sim(ac, env);
    ap.start(sim, t_start);
    FILE* out = track_csv ? std::fopen(track_csv, "w") : nullptr;
    if (out) std::fprintf(out, "t,ref_t,x,y,z,roll,pitch,yaw,airspeed,figure,ail,ele,rud,thr,xtrack\n");
    struct Fig { double xt_max = 0, xt_sum = 0; int n = 0; double v_min = 1e9; };
    std::vector<Fig> figs(20);
    const char* last_phase = "";
    int last_fig = -1;
    const double dt = sim.fixed_dt;
    double t = 0;
    for (; t < 900 && !ap.finished() && !sim.crashed(); t += dt) {
        Controls c = ap.update(sim, dt);
        sim.set_controls(c);
        sim.step(dt);
        Telemetry tel = sim.telemetry();
        int f = ap.figure();
        if (f > 0 && f < 20 && std::string(ap.phase()) == "figure") {
            figs[f].xt_max = std::max(figs[f].xt_max, ap.cross_track());
            figs[f].xt_sum += ap.cross_track(); ++figs[f].n;
            figs[f].v_min = std::min(figs[f].v_min, tel.airspeed);
        }
        if (std::string(ap.phase()) != last_phase || f != last_fig) {
            std::printf("  t %6.1f ref %6.1f  %-13s fig %2d  alt %5.1f  speed %4.1f  xtrack %5.1f\n", t, ap.ref_time(),
                        ap.phase(), f, -tel.pos.z, tel.airspeed, ap.cross_track());
            last_phase = ap.phase();
            last_fig = f;
        }
        if (out && static_cast<int>(t / dt) % 20 == 0)
            std::fprintf(out, "%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%d,%.3f,%.3f,%.3f,%.3f,%.2f\n", t, ap.ref_time(),
                         tel.pos.x, tel.pos.y, tel.pos.z, to_deg(tel.roll), to_deg(tel.pitch), to_deg(tel.yaw),
                         tel.airspeed, f, c.aileron, c.elevator, c.rudder, c.throttle, ap.cross_track());
    }
    if (out) std::fclose(out);
    std::printf("== %s after %.1f s (reference at %.1f s)\n",
                sim.crashed() ? "CRASHED" : ap.finished() ? "finished" : "stopped", t, ap.ref_time());
    for (int f = 1; f < 20; ++f)
        if (figs[f].n)
            std::printf("  figure %2d: cross-track mean %5.1f m, max %5.1f m, slowest %4.1f m/s\n", f,
                        figs[f].xt_sum / figs[f].n, figs[f].xt_max, figs[f].v_min);
}

void pitchstep(double ele, double v) {
    std::printf("== elevator step %+.2f at %.0f m/s ==\n   t     q(deg/s)  path(deg/s)  alpha  nz(g)\n", ele, v);
    Simulator s(g_ac);
    s.reset_in_air({150, -100, -150}, deg(90), v);
    Controls c; c.throttle = 0.6; c.elevator = 0.003;
    for (int i = 0; i < 500; ++i) { s.set_controls(c); s.step(s.fixed_dt); }
    c.elevator = ele;
    Vec3 v_prev = s.state().vel;
    for (int i = 1; i <= 1200; ++i) {
        s.set_controls(c);
        s.step(s.fixed_dt);
        if (i % 40 == 0) {
            Telemetry t = s.telemetry();
            Vec3 vv = s.state().vel;
            Vec3 dv = (vv - v_prev) / (40 * s.fixed_dt);
            Vec3 up = s.state().att.rotate(Vec3{0, 0, -1});
            double path_rate = dot(dv, up) / norm(vv);
            std::printf("  %.2f   %7.1f   %7.1f    %5.1f  %5.2f\n", i * s.fixed_dt, to_deg(t.omega.y),
                        to_deg(path_rate), to_deg(t.alpha), t.load_factor);
            v_prev = vv;
        }
        if (i % 40 == 39) v_prev = s.state().vel;
    }
}

double pull_g(double ele, double v) {
    Simulator s(g_ac);
    s.reset_in_air({150, -100, -150}, deg(90), v);
    Controls c; c.throttle = 0.75; c.elevator = 0.0;
    for (int i = 0; i < 500; ++i) { s.set_controls(c); s.step(s.fixed_dt); }
    double n0 = s.telemetry().load_factor;
    c.elevator += ele;
    double sum = 0; int n = 0;
    for (int i = 1; i <= 700; ++i) {
        s.set_controls(c); s.step(s.fixed_dt);
        if (i >= 400) { sum += s.telemetry().load_factor; ++n; }
    }
    return sum / n - n0;
}
void pullcal() {
    std::printf("== pull g (load factor added, 0.4-0.7 s after an elevator step) ==\n");
    for (double v : {22.0, 30.0}) {
        std::printf("  %2.0f m/s:", v);
        for (double e : {0.10, 0.25, 0.375, 0.5}) std::printf("  %3.0f%% %+5.2f g", e * 100, pull_g(e, v));
        std::printf("\n");
    }
    std::printf("  log (30 m/s): +2.8 g per 25%% (100 us); normal flying up to ~37%% (150 us)\n");
}

void snapcmp() {
    std::printf("== push snap at 28 m/s (log: ~0.75 s/turn, peak 506 deg/s, stops ~0.25 s) ==\n");
    for (double fm : {1.0, 0.0, -1.0}) {
        Simulator s(g_ac);
        s.reset_in_air({150, -100, -60}, deg(90), 28);
        SnapInput in;
        in.flap_mix = fm;
        if (std::getenv("LOGINPUT")) { in.aileron = 1.0; in.rudder = 0.3; }
        SnapResult r = run_snap(s, 28, 1.3, +1, -1, {}, in);
        std::printf("  flap mix %+.0f: 360 in %.2f s  peak %3.0f deg/s  stop %.2f s  overshoot %+3.0f\n", fm,
                    r.time_360, r.peak_roll_rate, r.time_to_stop, r.overshoot);
    }
}

struct TrimSetup {
    double cg_dx = 0, downthrust = 0, stab_inc = 0, wing_inc = 0;
};

Aircraft build(const TrimSetup& t) {
    Aircraft ac = airplane();
    shift_cg(ac, t.cg_dx);
    ac.propulsion.axis = {std::cos(t.downthrust), 0, std::sin(t.downthrust)};
    for (auto& sf : ac.surfaces) {
        if (sf.name.rfind("stab", 0) == 0) sf.incidence = t.stab_inc;
        if (sf.name.rfind("wing", 0) == 0) sf.incidence = t.wing_inc;
    }
    return ac;
}

struct TrimMetrics {
    double e_up, e_inv, upline, downline, down45, ke, thr_up, thr_chop;
};

TrimMetrics measure(const TrimSetup& t) {
    g_ac = build(t);
    TrimMetrics m{};
    LevelResult u = hold_level(22, +1, 10), i = hold_level(22, -1, 10);
    m.e_up = u.elevator;
    m.e_inv = i.elevator;
    Controls c;
    c.elevator = u.elevator;
    c.throttle = 1.0;
    m.upline = hands_off(0, deg(90), 22, c, 0.3, 2.0).up;
    c.throttle = 0.0;
    m.downline = hands_off(0, deg(-90), 15, c, 0.3, 2.0).up;
    m.down45 = hands_off(0, deg(-45), 18, c, 0.3, 2.0).up;
    for (double thr : {0.0, 1.0}) {
        Controls cc = c;
        cc.throttle = u.throttle;
        auto step = [thr](Simulator& s, Controls& ci) { if (s.telemetry().time > 0.5) ci.throttle = thr; };
        double d = hands_off(0, deg(u.alpha), 22, cc, 0.5, 1.0, step).up;
        (thr > 0 ? m.thr_up : m.thr_chop) = d;
    }
    g_ac = airplane();
    return m;
}

void print_metrics(const TrimSetup& t, const TrimMetrics& m) {
    std::printf("  cg %+4.0f mm  down %+.1f  stab %+.2f  wing %+.2f | e_up %+.3f e_inv %+.3f | up %+5.1f down %+5.1f d45 %+5.1f | thr+ %+5.1f chop %+5.1f\n",
                t.cg_dx * 1000, to_deg(t.downthrust), to_deg(t.stab_inc), to_deg(t.wing_inc), m.e_up,
                m.e_inv, m.upline, m.downline, m.down45, m.thr_up, m.thr_chop);
}

void trimgrid() {
    std::printf("== trim grid ==\n");
    for (double cg : {0.050, 0.055, 0.060})
        for (double dt : {1.75, 2.25})
            for (double si : {-0.3, -0.6}) {
                TrimSetup t{cg, deg(dt), deg(si), deg(0.5)};
                print_metrics(t, measure(t));
            }
}
}

int main(int argc, char** argv) {
    std::vector<const char*> words;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) csv_dir = argv[++i];
        else if (!std::strcmp(argv[i], "--airplane") && i + 1 < argc) chosen_airplane() = argv[++i];
        else words.push_back(argv[i]);
    }
    const std::string what = words.empty() ? "all" : words[0];
    auto number = [&](size_t i, double d) { return i < words.size() ? std::atof(words[i]) : d; };
    g_ac = airplane();
    if (what == "all" || what == "perf") perf();
    if (what == "all" || what == "level") level();
    if (what == "all" || what == "snap") snap();
    if (what == "all" || what == "spin") spin();
    if (what == "all" || what == "trim") trim();
    if (what == "trimscan") trimscan();
    if (what == "trimgrid") trimgrid();
    if (what == "cgsweep") cgsweep();
    if (what == "motor") motor();
    if (what == "compare") compare();
    if (what == "snapcmp") snapcmp();
    if (what == "pullcal") pullcal();
    if (what == "pitchstep") pitchstep(number(1, 0.3), number(2, 22.0));
    if (what == "autofly") autofly(number(1, 0.0), words.size() > 2 ? words[2] : nullptr);
    return 0;
}

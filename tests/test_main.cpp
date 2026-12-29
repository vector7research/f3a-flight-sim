// sim-core tests
#include <algorithm>
#include <cmath>
#include <random>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "../tools/airplanes.hpp"
#include "f3a/autopilot.hpp"
#include "f3a/scenarios.hpp"

using namespace f3a;

namespace {
int g_failed = 0, g_checks = 0;

void check(bool ok, const std::string& what, double value = NAN) {
    ++g_checks;
    if (!ok) {
        ++g_failed;
        if (std::isnan(value)) std::printf("  FAIL: %s\n", what.c_str());
        else std::printf("  FAIL: %s (value %.4g)\n", what.c_str(), value);
    }
}

void in_range(double v, double lo, double hi, const std::string& what) {
    check(v >= lo && v <= hi, what + " in [" + std::to_string(lo) + ", " + std::to_string(hi) + "]", v);
}

struct Test { const char* name; std::function<void()> fn; };

void test_math() {
    Quat q;
    for (int i = 0; i < 1000; ++i) q.integrate_body_rate({0, 0, kPi / 2}, 0.001);
    double r, p, y;
    q.to_euler(r, p, y);
    in_range(to_deg(y), 89.9, 90.1, "yaw after 1 s at 90 deg/s");
    Quat e = Quat::from_euler(deg(10), deg(20), deg(30));
    e.to_euler(r, p, y);
    in_range(to_deg(r), 9.999, 10.001, "euler roundtrip roll");
    in_range(to_deg(p), 19.999, 20.001, "euler roundtrip pitch");
    in_range(to_deg(y), 29.999, 30.001, "euler roundtrip yaw");
    Vec3 v = Quat::from_euler(0, 0, deg(90)).rotate({1, 0, 0});
    in_range(v.y, 0.999, 1.001, "heading 90 points along +y (flight line right)");
    Mat3 m = airplane().inertia;
    Vec3 id = m.inverse() * (m * Vec3{1, 2, 3});
    in_range(id.z, 2.999, 3.001, "inertia inverse");
}

void test_aero() {
    Airfoil af;
    in_range(static_attachment(af, 0.0), 0.99, 1.0, "attached at 0 deg");
    in_range(static_attachment(af, deg(25)), 0.0, 0.01, "separated at 25 deg");
    in_range(static_attachment(af, deg(-25)), 0.0, 0.01, "separated at -25 deg");
    double a3 = lift_slope_3d(af.cl_alpha_2d, 6.0, 0.85);
    SectionCoeffs c = section_coeffs(af, deg(5), 0, 0, 0, 1.0, 6.0, 0.85);
    in_range(c.cl, 0.95 * a3 * deg(5), 1.02 * a3 * deg(5), "attached lift slope");
    SectionCoeffs s90 = section_coeffs(af, deg(90), 0, 0, 0, 0.0, 6.0, 0.85);
    in_range(s90.cd, af.cd90 * 0.95, af.cd90 * 1.1, "flat-plate drag at 90 deg");
    SectionCoeffs post = section_coeffs(af, deg(18), 0, 0, 0, 0.0, 6.0, 0.85);
    SectionCoeffs pre = section_coeffs(af, deg(13), 0, 0, 0, 1.0, 6.0, 0.85);
    check(post.cl < pre.cl, "lift drops across the stall");
    SectionCoeffs neg = section_coeffs(af, deg(-18), 0, 0, 0, 0.0, 6.0, 0.85);
    in_range(neg.cl + post.cl, -1e-9, 1e-9, "symmetric section is odd in alpha");
    SectionCoeffs flap = section_coeffs(af, deg(2), deg(15), flap_effectiveness(0.25), 0.25, 1.0, 6.0, 0.85);
    SectionCoeffs noflap = section_coeffs(af, deg(2), 0, 0, 0.25, 1.0, 6.0, 0.85);
    check(flap.cl > noflap.cl + 0.3, "positive flap adds lift");
    in_range(flap_effectiveness(0.25), 0.45, 0.6, "flap effectiveness cf=0.25");

    Airfoil wing = airplane().surfaces[0].airfoil;
    double cn_prev = 0;
    for (double a = 20; a <= 90; a += 5) {
        SectionCoeffs c2 = section_coeffs(wing, deg(a), 0, 0, 0, 0.0, 5.9, 0.85);
        double chord_force = c2.cl * std::sin(deg(a)) - (c2.cd - wing.cd0) * std::cos(deg(a));
        double cn = c2.cl * std::cos(deg(a)) + (c2.cd - wing.cd0) * std::sin(deg(a));
        in_range(chord_force, -0.02, 0.02, "separated force is normal to the chord at " + std::to_string(int(a)));
        check(c2.cl > 0, "separated lift stays positive at " + std::to_string(int(a)), c2.cl);
        if (a >= 40) check(cn >= cn_prev - 1e-9, "deep-stall normal force does not fall with alpha", cn);
        cn_prev = cn;
    }
    SectionCoeffs w30 = section_coeffs(wing, deg(30), 0, 0, 0, 0.0, 5.9, 0.85);
    in_range(w30.cd, 0.3, 0.6, "stalled wing drag coefficient at 30 deg");
    SectionCoeffs w16 = section_coeffs(wing, deg(15), 0, 0, 0, 1.0, 5.9, 0.85);
    SectionCoeffs w20 = section_coeffs(wing, deg(20), 0, 0, 0, 0.0, 5.9, 0.85);
    in_range(w20.cl / w16.cl, 0.5, 0.9, "lift kept across the stall (flat-top ratio)");
    Airfoil tail = tail_airfoil();
    double tau = flap_effectiveness(0.42);
    auto dcl = [&](double a) {
        return section_coeffs(tail, deg(a), deg(-40), tau, 0.42, 1.0, 4.2, 0.85).cl -
               section_coeffs(tail, deg(a), 0, tau, 0.42, 1.0, 4.2, 0.85).cl;
    };
    check(std::fabs(dcl(12)) > std::fabs(dcl(-12)) * 1.1, "opposing deflection keeps more authority");
}

void test_airframe() {
    struct Want { const char* key; double span, wing, stab, mac, arm; };
    const Want wants[] = {{"bj-craft-epilogue", 1.880, 0.600, 0.160, 0.350, 1.174},
                          {"zn-line-xigris-c2", 1.884, 0.581, 0.159, 0.328, 1.110},
                          {"hui-yang-proteus-biplane", 1.750, 0.870, 0.168, 0.273, 1.152},
                          {"ca-model-voyager", 1.764, 0.857, 0.169, 0.264, 1.115}};
    for (const Want& w : wants) {
        Aircraft ac = airplane(w.key);
        const std::string who = std::string(": ") + w.key;
        double xmin = 1e9, xmax = -1e9, stab = 0;
        for (const auto& st : ac.fuselage.stations) { xmin = std::min(xmin, st.x); xmax = std::max(xmax, st.x); }
        in_range(ac.fuselage.stations.front().x, xmax - 1e-9, xmax + 1e-9, "first fuselage station is the nose" + who);
        xmax = std::max(xmax, ac.propulsion.position.x);
        for (const auto& sf : ac.surfaces) {
            for (const Section& k : sf.sections) xmin = std::min(xmin, k.le.x - k.chord);
            if (sf.kind == SurfaceKind::Stab) stab += sf.area();
        }
        in_range(xmax - xmin, 1.9, 2.0, "overall length (m)" + who);
        in_range(ac.wing_span, 0.995 * w.span, 1.005 * w.span, "wing span (m)" + who);
        in_range(ac.wing_area, 0.99 * w.wing, 1.01 * w.wing, "wing area (m^2)" + who);
        in_range(stab, 0.99 * w.stab, 1.01 * w.stab, "stab area (m^2)" + who);
        in_range(ac.mac, 0.99 * w.mac, 1.01 * w.mac, "mean chord (m)" + who);
        in_range(ac.tail_arm, 0.99 * w.arm, 1.01 * w.arm, "tail arm (m)" + who);
        Simulator sim(ac);
        double strips = 0;
        for (const Strip& st : sim.strips())
            if (ac.surfaces[st.surface].kind == SurfaceKind::Wing) strips += st.area;
        in_range(strips / ac.wing_area, 0.995, 1.005, "strips cover the wing" + who);
    }
}

void test_box() {
    BoxConfig b;
    check(box_status(b, {150, 0, -50}).inside, "centre of box is inside");
    check(box_status(b, {150, 300, -50}).out_right, "far right is out");
    check(box_status(b, {150, -300, -50}).out_left, "far left is out");
    check(box_status(b, {150, 0, -300}).out_top, "high is out (above 60 deg)");
    check(box_status(b, {-10, 0, -50}).behind, "behind the pilot is out");
    auto seg = box_frame_segments(b);
    check(seg.size() % 2 == 0 && seg.size() > 10, "box frame has segment pairs");
}

void test_ground() {
    for (const char* key : kAirplanes) {
        const std::string who = std::string(": ") + key;
        Simulator sim(airplane(key));
        sim.reset_on_ground();
        for (int i = 0; i < 3000; ++i) sim.step(sim.fixed_dt);
        Telemetry t = sim.telemetry();
        check(!t.crashed, "parked airplane does not crash" + who);
        check(t.on_ground, "parked airplane is on the ground" + who);
        in_range(norm(t.vel), 0, 0.05, "parked airplane is still" + who);
        in_range(to_deg(t.pitch), 3, 12, "taildragger three-point attitude" + who);
    }
}

void take_off(const char* key) {
    Simulator sim(airplane(key));
    sim.reset_on_ground(-40, deg(90));
    double y0 = sim.state().pos.y;
    bool airborne = false;
    double roll_dist = 0;
    for (int i = 0; i < 8000 && !airborne; ++i) {
        Controls c;
        c.throttle = std::min(1.0, i * 0.0005);
        c.elevator = sim.telemetry().airspeed > 11 ? 0.25 : -0.05;
        Telemetry t = sim.telemetry();
        c.rudder = std::clamp(-3.0 * wrap_pi(t.yaw - deg(90)), -1.0, 1.0);
        sim.set_controls(c);
        sim.step(sim.fixed_dt);
        if (!sim.telemetry().on_ground && -sim.state().pos.z > 1.0) {
            airborne = true;
            roll_dist = sim.state().pos.y - y0;
        }
    }
    const std::string who = std::string(": ") + key;
    check(airborne, "takes off" + who);
    check(!sim.crashed(), "takeoff without crash" + who);
    in_range(roll_dist, 5, 60, "takeoff distance (m)" + who);
}

void test_takeoff() {
    for (const char* key : kAirplanes) take_off(key);
}

void test_performance() {
    Simulator t(airplane());
    Controls c;
    c.throttle = 1;
    t.set_controls(c);
    for (int i = 0; i < 3000; ++i) {
        Vec3 pos = t.state().pos;
        t.step(t.fixed_dt);
        t.mutable_state().pos = pos;
        t.mutable_state().vel = {};
        t.mutable_state().omega = {};
    }
    in_range(t.telemetry().thrust / (kG * t.aircraft().mass), 1.1, 2.6, "static thrust / weight");

    Simulator l(airplane());
    l.reset_in_air({150, -100, -60}, deg(90), 22);
    LevelResult r = run_level(l, 22, 12);
    in_range(r.throttle, 0.3, 0.8, "level 22 m/s throttle");
    in_range(r.alpha, 1, 6, "level 22 m/s alpha (deg)");
    in_range(r.alt_error, 0, 2, "level 22 m/s altitude hold (m)");
}

void test_stall() {
    Simulator s(airplane());
    s.reset_in_air({150, 0, -200}, deg(90), 14);
    double amax = 0, smax = 0;
    for (int i = 0; i < 2000; ++i) {
        s.set_controls({0, 0, 1, 0});
        s.step(s.fixed_dt);
        Telemetry t = s.telemetry();
        amax = std::max(amax, to_deg(t.alpha));
        smax = std::max({smax, t.stall_left, t.stall_right});
    }
    const double stall = to_deg(s.aircraft().surfaces[0].airfoil.alpha_stall_pos);
    check(amax > stall - 2.5, "full elevator reaches the stall", amax);
    check(smax > 0.5, "wing separates in the stall", smax);
}

void test_snap() {
    struct Real { double speed, top_lo, top_hi, turn_lo, turn_hi; };
    const Real reals[] = {{22, 465, 750, 0.60, 0.90}, {30, 610, 920, 0.50, 0.90}};
    for (const char* key : kAirplanes)
        for (const Real& real : reals)
            for (int sign : {+1, -1})
                for (int dir : {+1, -1}) {
                    char who[80];
                    std::snprintf(who, sizeof who, ": %s at %.0f m/s, %s %s", key, real.speed,
                                  sign > 0 ? "pull" : "push", dir > 0 ? "right" : "left");
                    Simulator sim(airplane(key));
                    SnapInput in;
                    in.let_go = 325;
                    SnapResult r = run_snap(sim, real.speed, 1.6, dir, sign, {}, in);
                    check(r.rotation * dir > 0, std::string("snap turns the way it was asked") + who, r.rotation);
                    in_range(r.top, real.top_lo, real.top_hi, std::string("snap: highest roll rate (deg/s)") + who);
                    if (r.first_turn > 0)
                        in_range(r.first_turn, real.turn_lo, real.turn_hi, std::string("snap: first turn (s)") + who);
                    in_range(r.swing, 5.6, 15.4, std::string("snap: swing of the nose (deg)") + who);
                    in_range(r.kept, 0.83, 1.01, std::string("snap: speed kept") + who);
                    in_range(r.turned, 335, 410, std::string("snap: one turn, let go at 325 deg") + who);
                    check(r.peak_stall > (sign > 0 ? 0.4 : 0.2), std::string("snap: a good part of one wing stalls") + who, r.peak_stall);
                    in_range(r.time_to_stop, 0, 0.30, std::string("snap stops on neutral sticks (s)") + who);
                }
    {
        SnapResult r[2];
        for (int k = 0; k < 2; ++k) {
            Simulator sim(airplane("hui-yang-proteus-biplane"));
            r[k] = run_snap(sim, 22, 1.3, k ? -1 : +1, +1);
        }
        in_range(r[0].rotation + r[1].rotation, -1.0, 1.0, "contra drive: left and right snaps mirror");
        in_range(r[0].time_360 - r[1].time_360, -0.005, 0.005, "left and right snaps take the same time");
    }
    {
        SnapResult r[2];
        for (int k = 0; k < 2; ++k) {
            Simulator sim(airplane());
            SnapInput in;
            in.elevator = k ? 0.75 : 0.30;
            in.let_go = 325;
            r[k] = run_snap(sim, 30, 1.6, +1, +1, {}, in);
        }
        check(r[1].swing > r[0].swing + 2, "a deeper snap swings more (deg)", r[1].swing - r[0].swing);
        check(r[1].kept < r[0].kept - 0.02, "a deeper snap costs more speed", r[0].kept - r[1].kept);
    }
    {
        Simulator sim(airplane());
        SnapInput in;
        in.elevator = 0.5;
        in.lead = 0.25;
        SnapResult r = run_snap(sim, 22, 1.3, +1, +1, {}, in);
        check(r.pitch_break_deg > 8, "pitch break before the rotation (deg)", r.pitch_break_deg);
        check(r.rotation > 300, "snap after a long elevator lead still rotates", r.rotation);
    }
    {
        Simulator sim(airplane());
        SnapInput in;
        in.aileron = 0;
        in.elevator = 0.75;
        SnapResult r = run_snap(sim, 22, 1.3, +1, +1, {}, in);
        check(r.rotation > 170, "rudder+elevator snap autorotates", r.rotation);
        check(r.peak_stall > 0.8, "rudder+elevator snap is stalled", r.peak_stall);
    }
}

void test_spin() {
    for (const char* key : kAirplanes) {
        for (int dir : {+1, -1}) {
            Simulator sim(airplane(key));
            SpinResult r = run_spin(sim, 8.0, dir, {}, 0.0);
            std::string d = std::string(": ") + key + (dir > 0 ? " right" : " left");
            in_range(r.turn_rate, 220, 380, "spin: rotation (deg/s)" + d);
            in_range(r.nose, -75, -56, "spin: nose (deg)" + d);
            in_range(r.airspeed, 12.5, 20.5, "spin: speed (m/s)" + d);
            in_range(r.fall_per_turn, 15, 22, "spin: fall for each turn (m)" + d);
            check(r.stall_inner > 0.8, "spin: inner wing stalled" + d, r.stall_inner);
            check(r.recovered, "spin recovers with neutral sticks" + d);
            in_range(r.recovery_turns, 0, 0.5, "spin: turns to recover" + d);
            in_range(r.exit_alpha, 0, 8, "flying again after the recovery (alpha deg)" + d);
        }
        {
            Simulator sim(airplane(key));
            SpinInput in;
            in.recovery_rudder = -1;
            in.recovery_elevator = -0.3;
            SpinResult r = run_spin(sim, 8.0, +1, {}, in);
            check(r.recovered && r.recovery_turns < 0.5, std::string("spin recovers with opposite rudder: ") + key, r.recovery_turns);
        }
        {
            Simulator sim(airplane(key)), plain(airplane(key));
            SpinResult r = run_spin(sim, 8.0, +1, {}, 0.5), q = run_spin(plain, 8.0, +1, {}, 0.0);
            check(r.turn_rate > q.turn_rate + 50, std::string("into-spin aileron: faster: ") + key, r.turn_rate - q.turn_rate);
            check(r.recovered && r.recovery_turns < 0.5, std::string("into-spin aileron: recovers: ") + key, r.recovery_turns);
        }
        {
            Simulator sim(airplane(key));
            SpinInput in;
            in.elevator = -1;
            SpinResult r = run_spin(sim, 8.0, +1, {}, in);
            in_range(r.turn_rate, 190, 380, std::string("inverted spin: rotation (deg/s): ") + key);
            in_range(r.nose, -75, -56, std::string("inverted spin: nose (deg): ") + key);
            check(r.recovered && r.recovery_turns < 0.5, std::string("inverted spin recovers: ") + key, r.recovery_turns);
        }
    }
}

void test_spin_control_space() {
    double worst_turns = 0, worst_alpha = 0;
    bool all = true;
    for (double el : {1.0, -1.0}) for (double ail : {-1.0, 0.0, 1.0}) for (double thr : {0.0, 1.0}) {
        Simulator sim(airplane());
        SpinInput in;
        in.elevator = el;
        in.aileron = ail;
        in.throttle = thr;
        SpinResult r = run_spin(sim, 6.0, +1, {}, in);
        all = all && r.recovered;
        worst_turns = std::max(worst_turns, r.recovery_turns);
        worst_alpha = std::max(worst_alpha, r.exit_alpha);
    }
    check(all, "every spin in the control space recovers on neutral sticks");
    in_range(worst_turns, 0, 1.0, "worst recovery (turns)");
    in_range(worst_alpha, 0, 8, "worst alpha after recovery (deg)");

    Simulator sim(airplane());
    sim.reset_in_air({150, 0, -900}, 0, 10);
    RigidState& st = sim.mutable_state();
    st.att = Quat::from_euler(0, deg(-20), 0);
    st.vel = {0, 0, 10};
    st.omega = st.att.inv_rotate(Vec3{0, 0, 7.0});
    st.prop_omega = 200;
    st.servo = {0, deg(40), deg(40)};
    Vec3 f, m;
    for (int i = 0; i < 800; ++i) sim.evaluate(f, m, sim.fixed_dt);
    Controls pro;
    pro.elevator = 1;
    pro.rudder = 1;
    double amax = 0;
    for (int i = 0; i < 9000; ++i) {
        sim.set_controls(pro);
        sim.step(sim.fixed_dt);
        if (i >= 5000) amax = std::max(amax, to_deg(sim.telemetry().alpha));
    }
    in_range(amax, 11, 45, "flat rotation decays to the normal spin (alpha deg)");
    for (int i = 0; i < 4000; ++i) {
        sim.set_controls(Controls{});
        sim.step(sim.fixed_dt);
    }
    in_range(std::fabs(to_deg(sim.telemetry().alpha)), 0, 8, "and recovers on neutral sticks (alpha deg)");
    in_range(std::fabs(to_deg(sim.state().att.rotate(sim.state().omega).z)), 0, 30,
             "and stops rotating (deg/s)");
}

void test_determinism() {
    auto run = [] {
        Environment env;
        env.turbulence = 1.0;
        env.wind_speed = 4;
        Simulator s(airplane(), env);
        s.reset_in_air({150, 0, -80}, deg(90), 22);
        for (int i = 0; i < 3000; ++i) {
            s.set_controls({0.6, 0.3 * std::sin(i * 0.003), 0.2, 0.1});
            s.step(s.fixed_dt);
        }
        return s.state().pos;
    };
    Vec3 a = run(), b = run();
    check(a.x == b.x && a.y == b.y && a.z == b.z, "simulation is deterministic");
}

void test_advance() {
    Simulator s(airplane());
    s.reset_in_air({150, 0, -80}, deg(90), 22);
    double alpha = s.advance(1.0 / 90.0);
    in_range(s.state().time, 0.010, 0.0112, "advance runs fixed steps for a 90 Hz frame");
    in_range(alpha, 0, 1, "interpolation fraction");
}
}

void test_governor() {
    auto line = [](EscMode mode, int dir, double stick, double& v_end, double& rpm_lo, double& rpm_hi) {
        Aircraft ac = airplane("hui-yang-proteus-biplane");
        ac.propulsion.esc_mode = mode;
        Simulator s(ac);
        double v0 = dir > 0 ? 22.0 : 15.0;
        s.reset_in_air({150, -100, -150}, deg(90), v0);
        RigidState& st = s.mutable_state();
        st.att = Quat::from_euler(0, deg(90 * dir), deg(90));
        st.vel = st.att.rotate(Vec3{1, 0, 0}) * v0;
        Controls c;
        c.throttle = stick;
        s.set_controls(c);
        rpm_lo = 1e9; rpm_hi = 0;
        for (int i = 0; i < 4000; ++i) {
            s.step(s.fixed_dt);
            if (i > 500) { rpm_lo = std::min(rpm_lo, s.telemetry().rpm); rpm_hi = std::max(rpm_hi, s.telemetry().rpm); }
        }
        v_end = norm(s.state().vel);
    };
    double vg, lo, hi, vt, tlo, thi;
    line(EscMode::Governor, +1, 3200.0 / 4300.0, vg, lo, hi);
    in_range(lo, 3050, 3200, "governor up-line: lowest rpm (target 3200)");
    in_range(hi, 3150, 3260, "governor up-line: highest rpm");
    line(EscMode::Throttle, +1, 0.64, vt, tlo, thi);
    check(tlo < lo - 60, "throttle mode sags more on the up-line than the governor", tlo);
    line(EscMode::Governor, -1, 1400.0 / 4300.0, vg, lo, hi);
    in_range(lo, 1300, 1450, "governor down-line: lowest rpm (target 1400)");
    in_range(hi, 1400, 1600, "governor down-line: highest rpm");
    line(EscMode::Throttle, -1, 1400.0 / 5200.0, vt, tlo, thi);
    check(thi - tlo > 400, "throttle mode: down-line rpm wanders with speed", thi - tlo);
    check(vg < vt - 1.0, "governor brakes the down-line harder than throttle mode", vt - vg);

    Aircraft ac = airplane("hui-yang-proteus-biplane");
    ac.propulsion.esc_mode = EscMode::Governor;
    Simulator s(ac);
    Controls c;
    c.throttle = 1.0;
    s.set_controls(c);
    for (int i = 0; i < 500; ++i) {
        Vec3 p = s.state().pos;
        s.step(s.fixed_dt);
        s.mutable_state().pos = p; s.mutable_state().vel = {}; s.mutable_state().omega = {};
    }
    in_range(s.telemetry().rpm_target, 1700, 1800, "governor target after 0.5 s at 3500 rpm/s");
    for (int i = 0; i < 2500; ++i) {
        Vec3 p = s.state().pos;
        s.step(s.fixed_dt);
        s.mutable_state().pos = p; s.mutable_state().vel = {}; s.mutable_state().omega = {};
    }
    in_range(s.telemetry().rpm, 4200, 4350, "governor holds max rpm static");
    c.throttle = 0;
    s.set_controls(c);
    for (int i = 0; i < 3000; ++i) {
        Vec3 p = s.state().pos;
        s.step(s.fixed_dt);
        s.mutable_state().pos = p; s.mutable_state().vel = {}; s.mutable_state().omega = {};
    }
    in_range(s.telemetry().rpm, 0, 200, "governor stops the prop (brake on stop)");
}

LevelResult hold_level(const Aircraft& ac, double v, int sign, double seconds = 12.0) {
    Simulator sim(ac);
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

void test_cg() {
    auto level = [](double dx, int sign) {
        Aircraft ac = airplane();
        shift_cg(ac, dx);
        return hold_level(ac, 22, sign);
    };
    double up_f = level(-0.03, +1).elevator, inv_f = level(-0.03, -1).elevator;
    double up_a = level(+0.03, +1).elevator, inv_a = level(+0.03, -1).elevator;
    check(up_a < up_f - 0.01, "aft CG needs less up elevator upright", up_f - up_a);
    check((up_a - inv_a) < (up_f - inv_f) - 0.02,
          "aft CG: upright and inverted trims closer together (less static margin)",
          (up_f - inv_f) - (up_a - inv_a));
}

void test_wind() {
    Environment env;
    env.wind_speed = 6;
    env.wind_from = 0;
    env.tree_wake = false;
    WindModel w;
    w.reset(env);
    double v2 = norm(w.at(env, {0, 0, -2})), v10 = norm(w.at(env, {0, 0, -10})), v50 = norm(w.at(env, {0, 0, -50}));
    in_range(v10, 5.99, 6.01, "mean wind at 10 m");
    in_range(v2 / v10, std::log(2 / 0.03) / std::log(10 / 0.03) - 0.01, std::log(2 / 0.03) / std::log(10 / 0.03) + 0.01,
             "log profile at 2 m");
    in_range(v50 / v10, 1.25, 1.31, "log profile at 50 m");

    double s2[3] = {0, 0, 0}, c1 = 0, c300 = 0, n0 = 0;
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> u(-3000, 3000);
    for (int i = 0; i < 4000; ++i) {
        Vec3 p{u(rng), u(rng), -60};
        Vec3 a = w.field(p), b = w.field(p + Vec3{0, 1, 0}), c = w.field(p + Vec3{0, 300, 0});
        s2[0] += a.x * a.x; s2[1] += a.y * a.y; s2[2] += a.z * a.z;
        c1 += a.z * b.z; c300 += a.z * c.z; n0 += 1;
    }
    for (int k = 0; k < 3; ++k) in_range(std::sqrt(s2[k] / n0), 0.8, 1.2, "turbulence field rms, component " + std::to_string(k));
    in_range(c1 / s2[2], 0.9, 1.0, "turbulence correlation over 1 m");
    in_range(c300 / s2[2], -0.25, 0.25, "turbulence correlation over 300 m");

    env.turbulence = 1.0;
    Vec3 sg = w.sigmas(env, 50);
    double w20 = 6 * std::log(6.1 / 0.03) / std::log(10 / 0.03);
    in_range(sg.z, 0.099 * w20, 0.101 * w20, "sigma_w = 0.1 W20");
    in_range(sg.x / sg.z, 1.55, 1.65, "sigma_u / sigma_w at 50 m");

    env.turbulence = 0;
    env.tree_wake = true;
    double R = 620 + 140 * std::sin(1.0);
    double shel = norm(w.mean_at(env, {R - 100, 0, -5})) / norm(w.mean_at(env, {0, 0, -5}));
    check(shel < 0.9, "less wind just downwind of the trees", shel);
    double high = norm(w.mean_at(env, {R - 100, 0, -80})) / norm(w.mean_at(env, {0, 0, -80}));
    in_range(high, 0.98, 1.02, "no shelter well above the trees");

    auto roll_rms = [](double level) {
        Environment e;
        e.wind_speed = 6;
        e.wind_from = deg(-80);
        e.turbulence = level;
        e.tree_wake = false;
        Simulator s(airplane("hui-yang-proteus-biplane"), e);
        s.reset_in_air({150, -100, -60}, deg(90), 22);
        Controls c;
        c.throttle = 0.6;
        c.elevator = 0.0;
        s.set_controls(c);
        double acc = 0;
        int n = 0;
        for (int i = 0; i < 4000; ++i) {
            s.step(s.fixed_dt);
            if (i > 500) { acc += s.state().omega.x * s.state().omega.x; ++n; }
        }
        return to_deg(std::sqrt(acc / n));
    };
    double calm = roll_rms(0), rough = roll_rms(1.5);
    check(calm < 1.0, "no roll disturbance without turbulence", calm);
    check(rough > 1.5, "turbulence across the span rolls the airplane (deg/s rms)", rough);
}

void test_autopilot() {
    struct Flight { double sum[20] = {}, worst[20] = {}; int n[20] = {}; bool crashed = false, finished = false, loaded = false; double t = 0;
                    double ground_off = 0, ground_left = 0, ground_right = 0;
                    double snap_from = 0, snap_drop = 0, snap_nose = -kPi;
                    double spin_at = 0, spin_top = 0, spin_end = 0;
                    bool spun = false;
                    double spin_nose = 0, nose_at = 0;
                    double over_nose = -kPi, line_nose = -kPi, tilt = 0;
                    double roll_top = 0, roll_t = 0, roll_out = 0;
                    double hand = 0;
                    double off_t = 0, off_v = 0, climb_g = 0, sink = 0; };
    std::vector<Flight> flights(std::size(kAirplanes));
    std::vector<std::thread> threads;
    for (size_t k = 0; k < flights.size(); ++k)
        threads.emplace_back([&, k] {
            Flight& fl = flights[k];
            Autopilot ap;
            if (!(fl.loaded = ap.load(F3A_SOURCE_DIR "/godot/sequences/p27.ref"))) return;
            Aircraft ac = airplane(kAirplanes[k]);
            ac.propulsion.esc_mode = EscMode::Governor;
            Simulator sim(ac);
            ap.start(sim, 0.0);
            double throttle = 0, since_over = 10;
            Vec3 plane;
            for (; fl.t < 700 && !ap.finished() && !sim.crashed(); fl.t += sim.fixed_dt) {
                const Controls c = ap.update(sim, sim.fixed_dt);
                if (fl.t > 0) fl.hand = std::max(fl.hand, std::fabs(c.throttle - throttle) / sim.fixed_dt);
                throttle = c.throttle;
                sim.set_controls(c);
                sim.step(sim.fixed_dt);
                const Vec3 ahead = sim.state().att.rotate({1, 0, 0});
                if (std::string(ap.phase()) == "stall turn") {
                    if (since_over > 0) plane = sim.state().att.rotate({0, 0, 1});
                    since_over = 0;
                    fl.tilt = std::max(fl.tilt, std::asin(std::fabs(dot(sim.state().att.rotate({0, 1, 0}), plane))));
                } else {
                    if (since_over == 0) fl.over_nose = std::max(fl.over_nose, std::asin(-ahead.z));
                    since_over += sim.fixed_dt;
                    if (since_over < 1.5) fl.line_nose = std::max(fl.line_nose, std::asin(-ahead.z));
                }
                const double p = std::fabs(sim.state().omega.x);
                if (std::string(ap.phase()) == "snap") fl.roll_top = std::max(fl.roll_top, p), fl.roll_out = 0;
                if (fl.roll_top > 0 && p > 0.9 * fl.roll_top && fl.roll_out == 0) fl.roll_t = fl.t;
                if (fl.roll_top > 0 && fl.roll_out == 0 && p < 0.1 * fl.roll_top) fl.roll_out = fl.t - fl.roll_t;
                if (sim.telemetry().on_ground) {
                    const Vec3 p = sim.state().pos;
                    fl.ground_off = std::max(fl.ground_off, std::fabs(p.x - sim.box().runway_offset));
                    fl.ground_left = std::min(fl.ground_left, p.y);
                    fl.ground_right = std::max(fl.ground_right, p.y);
                }
                if (std::string(ap.phase()) == "snap") {
                    if (fl.snap_nose == -kPi) fl.snap_from = -sim.state().pos.z;
                    fl.snap_nose = std::asin(-sim.state().att.rotate({1, 0, 0}).z);
                    fl.snap_drop = std::max(fl.snap_drop, fl.snap_from + sim.state().pos.z);
                }
                if (std::string(ap.phase()).rfind("spin", 0) == 0) {
                    const Quat& att = sim.state().att;
                    const Vec3 nose = att.rotate({1, 0, 0}), wing = att.rotate({0, 1, 0});
                    const Vec3 w = wing - (Vec3{0, 0, 1} + nose) * (wing.z / std::max(1.0 + nose.z, 1e-3));
                    const double h = std::atan2(w.y, w.x);
                    if (!fl.spun) fl.nose_at = std::atan2(nose.y, nose.x);
                    if (fl.spun) fl.spin_end += std::remainder(h - fl.spin_at, 2 * kPi);
                    fl.spun = true;
                    fl.spin_at = h;
                    if (std::fabs(fl.spin_end) > std::fabs(fl.spin_top)) {
                        fl.spin_top = fl.spin_end;
                        fl.spin_nose = std::remainder(std::atan2(nose.y, nose.x) - fl.nose_at, 2 * kPi);
                    }
                }
                if (fl.t > 1.0 && fl.t < 12.0) {
                    if (sim.telemetry().on_ground) {
                        fl.off_t = fl.t;
                        fl.off_v = norm(sim.state().vel);
                    } else {
                        fl.climb_g = std::max(fl.climb_g, sim.telemetry().load_factor);
                        fl.sink = std::max(fl.sink, sim.state().vel.z);
                    }
                }
                int f = ap.figure();
                if (f > 0 && f < 20 && std::string(ap.phase()) == "figure") {
                    fl.sum[f] += ap.cross_track(); ++fl.n[f];
                    fl.worst[f] = std::max(fl.worst[f], ap.cross_track());
                }
            }
            fl.crashed = sim.crashed();
            fl.finished = ap.finished();
        });
    for (auto& t : threads) t.join();
    for (size_t k = 0; k < flights.size(); ++k) {
        const Flight& fl = flights[k];
        const std::string who = std::string("autopilot P-27, ") + kAirplanes[k];
        check(fl.loaded, who + ": the reference loads");
        check(!fl.crashed, who + ": no crash", fl.t);
        check(fl.finished, who + ": lands and stops", fl.t);
        const BoxConfig box;
        in_range(fl.ground_off, 0, 1.0, who + ": off the runway's centre line on the ground (m)");
        in_range(fl.ground_left, -0.5 * box.runway_length, 0, who + ": leftmost point on the ground (m)");
        in_range(fl.ground_right, 0, 0.5 * box.runway_length, who + ": rightmost point on the ground (m)");
        in_range(fl.off_t, 4.5, 6.5, who + ": time to lift-off (s)");
        in_range(fl.off_v, 16, 20.5, who + ": speed at lift-off (m/s)");
        in_range(fl.climb_g, 1.0, 1.6, who + ": most g in the climb-out");
        in_range(fl.sink, 0, 0.1, who + ": sinking after lift-off (m/s)");
        in_range(std::fabs(fl.spin_top) / (2 * kPi), 1.95, 2.06, who + ": turns before the spin reverses");
        in_range(std::fabs(to_deg(fl.spin_nose)), 0, 30, who + ": nose off the flight line as the spin reverses (deg)");
        in_range(std::fabs(to_deg(fl.spin_end)), 0, 15, who + ": heading after the spin, off the entry's (deg)");
        in_range(to_deg(fl.snap_nose), -8, 8, who + ": nose at the end of the snap (deg)");
        in_range(fl.snap_drop, 0, 2.0, who + ": height lost in the snap (m)");
        in_range(fl.roll_out, 0.20, 0.40, who + ": time the snap's roll takes to run out (s)");
        in_range(to_deg(fl.over_nose), -90, -80, who + ": nose at the end of a stall turn (deg)");
        in_range(to_deg(fl.line_nose), -90, -78, who + ": nose on the way down from it (deg)");
        in_range(to_deg(fl.tilt), 0, 25, who + ": wings off the plane of a stall turn (deg)");
        in_range(fl.hand, 0.1, 0.31, who + ": fastest the throttle moves (full travel per second)");
        for (int f = 1; f <= 17; ++f) {
            check(fl.n[f] > 0, who + ": figure " + std::to_string(f) + " flown");
            if (!fl.n[f]) continue;
            in_range(fl.sum[f] / fl.n[f], 0, 3.0, who + ", figure " + std::to_string(f) + ": mean cross-track (m)");
            in_range(fl.worst[f], 0, 20.0, who + ", figure " + std::to_string(f) + ": worst cross-track (m)");
        }
    }
}

void test_stall_turn_wind() {
    const double from[] = {-80, 100, 0};
    struct Flight { double sum = 0, moved = 0, off = 0; int n = 0, pivots = 0, seen = 0; bool crashed = false; };
    std::vector<Flight> flights(std::size(kAirplanes) * std::size(from));
    std::vector<std::thread> threads;
    for (size_t k = 0; k < flights.size(); ++k)
        threads.emplace_back([&, k] {
            Flight& fl = flights[k];
            Autopilot ap;
            if (!ap.load(F3A_SOURCE_DIR "/godot/sequences/p27.ref")) return;
            Aircraft ac = airplane(kAirplanes[k / std::size(from)]);
            ac.propulsion.esc_mode = EscMode::Governor;
            Environment env;
            env.wind_speed = 6;
            env.wind_from = deg(from[k % std::size(from)]);
            env.turbulence = 1.0;
            env.gustiness = 0.5;
            Simulator sim(ac, env);
            const RefFigure& m = ap.figures()[12];
            Vec3 line[2];
            int& seen = fl.seen;
            for (size_t i = 1; i < ap.reference().size(); ++i) {
                const RefSample &a = ap.reference()[i - 1], &b = ap.reference()[i];
                if (b.t > m.t0 && b.t < m.t1 && b.kind == Autopilot::StallTurnKind && a.kind != b.kind && seen < 2)
                    line[seen++] = b.pos;
            }
            ap.start(sim, m.t0 - 0.5);
            Vec3 at;
            bool pivoting = false, down = false;
            for (double t = 0; t < 90 && ap.next_figure() <= 13 && !sim.crashed(); t += sim.fixed_dt) {
                sim.set_controls(ap.update(sim, sim.fixed_dt));
                sim.step(sim.fixed_dt);
                const Vec3 p = sim.state().pos;
                const bool now = std::string(ap.phase()) == "stall turn";
                if (now && !pivoting) { ++fl.pivots; at = p; down = true; }
                pivoting = now;
                if (now) fl.moved = std::max(fl.moved, std::hypot(p.x - at.x, p.y - at.y));
                if (-p.z < 125) down = false;
                if (down && fl.pivots <= seen) {
                    const Vec3& q = line[fl.pivots - 1];
                    fl.off = std::max(fl.off, std::hypot(p.x - q.x, p.y - q.y));
                }
                if (ap.figure() == 13 && !now) { fl.sum += ap.cross_track(); ++fl.n; }
            }
            fl.crashed = sim.crashed();
        });
    for (auto& t : threads) t.join();
    for (size_t k = 0; k < flights.size(); ++k) {
        const Flight& fl = flights[k];
        const std::string who = std::string("figure 13 in 6 m/s, ") + kAirplanes[k / std::size(from)] + ", wind from " +
                                std::to_string(static_cast<int>(from[k % std::size(from)]));
        check(fl.seen == 2, who + ": the template has two pivots", fl.seen);
        check(!fl.crashed && fl.pivots == 2, who + ": both stall turns flown", fl.pivots);
        if (fl.pivots != 2) continue;
        in_range(fl.moved, 0, 10.0, who + ": moved during a pivot (m)");
        in_range(fl.off, 0, 12.0, who + ": off the line on the way down (m)");
        in_range(fl.sum / fl.n, 0, 4.0, who + ": mean cross-track (m)");
    }
}

void test_biplane() {
    for (const char* key : {"hui-yang-proteus-biplane", "ca-model-voyager"}) {
        Aircraft ac = airplane(key);
        double z[2] = {0, 0};
        for (const Surface& s : ac.surfaces)
            if (s.kind == SurfaceKind::Wing) z[s.group] = s.sections.front().le.z;
        auto polar = [&](std::vector<int> groups, double& slope, double& induced) {
            Aircraft b = ac;
            b.surfaces.clear();
            for (const Surface& s : ac.surfaces)
                if (s.kind == SurfaceKind::Wing)
                    for (int g : groups) if (s.group == g) b.surfaces.push_back(s);
            b.fuselage.stations.clear();
            Simulator sim(b);
            double cl[2], cd[2], area = 0;
            for (const Surface& s : b.surfaces) area += s.area();
            for (int k = 0; k < 2; ++k) {
                const double a = deg(k ? 5 : 1), v = 25;
                RigidState& st = sim.mutable_state();
                st = RigidState{};
                st.pos = {150, 0, -300};
                st.vel = Vec3{std::cos(a), 0, std::sin(a)} * v;
                Vec3 f, m;
                for (int i = 0; i < 100; ++i) sim.evaluate(f, m, 0.02);
                const double q = 0.5 * 1.225 * v * v * area;
                cl[k] = -(f.z * std::cos(a) - f.x * std::sin(a)) / q;
                cd[k] = -(f.x * std::cos(a) + f.z * std::sin(a)) / q;
            }
            slope = (cl[1] - cl[0]) / deg(4);
            induced = (cd[1] - cd[0]) / (cl[1] * cl[1] - cl[0] * cl[0]);
        };
        double a1, k1, a2, k2;
        polar({0}, a1, k1);
        polar({0, 1}, a2, k2);
        const double r = std::fabs(z[0] - z[1]) / ac.wing_span, sigma = (1 - 0.66 * r) / (1.055 + 3.7 * r);
        in_range(k2 / k1, 0.93 * (1 + sigma), 1.07 * (1 + sigma), std::string("biplane: drag due to lift, Prandtl's 1 + sigma: ") + key);
        in_range(a2 / a1, 0.75, 0.88, std::string("biplane: lift slope against one wing alone: ") + key);
    }
}

void test_balance() {
    for (const char* key : kAirplanes) {
        const std::string who = std::string(": ") + key;
        Aircraft ac = airplane(key);
        TrimPoint t = trim_level(ac, kCruise);
        check(t.ok, "flies level at cruise" + who);
        in_range(std::max({std::fabs(t.aileron), std::fabs(t.elevator), std::fabs(t.rudder)}), 0, 0.002, "hands off at cruise" + who);
        {
            Aircraft flown = ac;
            flown.propulsion.esc_mode = EscMode::Governor;
            Simulator sim(flown);
            sim.reset_in_air({150, 0, -300}, deg(90), kCruise);
            RigidState& st = sim.mutable_state();
            st.att = Quat::from_euler(0, t.alpha, deg(90));
            st.vel = Vec3{0, kCruise, 0};
            st.prop_omega = t.rpm * 2 * kPi / 60;
            Controls c;
            c.throttle = t.rpm / flown.propulsion.gov_max_rpm;
            double roll = 0;
            for (int i = 0; i < 2000; ++i) {
                sim.set_controls(c);
                sim.step(sim.fixed_dt);
                roll += to_deg(sim.state().omega.x) * sim.fixed_dt;
            }
            in_range(roll, -3, 3, "two seconds hands off at cruise: roll (deg)" + who);
            in_range(to_deg(std::asin(-sim.state().vel.z / norm(sim.state().vel))), -2, 2, "and climb (deg)" + who);
        }
        Handling h = measure_handling(ac);
        in_range(h.static_margin, 0.20, 0.40, "static margin" + who);
        TrimPoint u = trim_level(ac, 30, 0), i = trim_level(ac, 30, kPi);
        in_range(u.elevator - i.elevator, 0.06, 0.13, "elevator from upright to inverted" + who);
        TrimPoint k = trim_level(ac, 24, kPi / 2);
        check(k.ok && std::fabs(k.rudder) < 0.6, "holds a knife edge at 24 m/s" + who, k.rudder);
        Aircraft aft = ac;
        shift_cg(aft, 0.05 * ac.mac);
        in_range(h.static_margin - measure_handling(aft).static_margin, 0.045, 0.055, "5% of the chord aft takes 5% off the margin" + who);
    }
}

void test_cures() {
    auto turn = [](const Aircraft& a, double roll, double pitch, double share, double stick) {
        Simulator s(a);
        s.reset_in_air({150, 0, -300}, deg(90), 20);
        RigidState& st = s.mutable_state();
        st.att = Quat::from_euler(deg(roll), deg(pitch), deg(90));
        st.vel = st.att.rotate(Vec3{1, 0, 0}) * (share * kCruise);
        st.prop_omega = stick * a.propulsion.gov_max_rpm * 2 * kPi / 60;
        Controls c;
        c.throttle = stick;
        Vec3 v0, up;
        for (int i = 0; i < 1200; ++i) {
            s.set_controls(c);
            s.step(s.fixed_dt);
            if (i == 400) { v0 = normalized(s.state().vel); up = s.state().att.rotate(Vec3{0, 0, -1}); }
        }
        return to_deg(std::asin(dot(normalized(s.state().vel), normalized(up - v0 * dot(up, v0))))) / 0.8;
    };
    for (const char* key : kAirplanes) {
        const std::string who = std::string(": ") + key;
        Aircraft base = airplane(key);
        base.propulsion.esc_mode = EscMode::Governor;
        trim_neutral(base);
        Aircraft aft = base, wing = base, down = base;
        shift_cg(aft, 0.03 * base.mac);
        for (Surface& s : wing.surfaces) if (s.kind == SurfaceKind::Wing) s.incidence += deg(0.5);
        double d = std::atan2(down.propulsion.axis.z, down.propulsion.axis.x) + deg(0.5);
        down.propulsion.axis = {std::cos(d), down.propulsion.axis.y, std::sin(d)};
        for (Aircraft* a : {&aft, &wing, &down}) trim_neutral(*a);
        struct Line { const char* name; double roll, pitch, share, stick; };
        const double cruise = trim_level(base, kCruise).rpm / base.propulsion.gov_max_rpm, idle = 1400.0 / 4300;
        for (const Line& l : {Line{"level, full throttle", 0, 0, 1, 1}, Line{"45 up inverted", 180, 45, .83, cruise},
                              Line{"vertical up", 0, 90, .8, cruise}, Line{"vertical down", 0, -90, .8, idle},
                              Line{"level inverted", 180, 0, 1, cruise}}) {
            double was = turn(base, l.roll, l.pitch, l.share, l.stick);
            check(turn(aft, l.roll, l.pitch, l.share, l.stick) < was - 0.1, std::string("CG aft: less toward the canopy, ") + l.name + who);
            check(std::fabs(turn(wing, l.roll, l.pitch, l.share, l.stick) - was) < 0.7, std::string("wing +0.5 deg: next to nothing, ") + l.name + who);
        }
        check(turn(aft, 0, 0, 1, idle) > turn(base, 0, 0, 1, idle) + 0.05, "CG aft: less toward the belly, level at low throttle" + who);
        double up = turn(down, 0, 90, .8, 1) - turn(base, 0, 90, .8, 1);
        in_range(up, -3.0, -1.0, "down thrust +0.5 deg on an up line at full throttle (deg/s; bench -2.1)" + who);
    }
}

int main() {
    std::vector<Test> tests = {
        {"math", test_math},           {"aero", test_aero},     {"airframe", test_airframe}, {"box", test_box},
        {"ground", test_ground},       {"takeoff", test_takeoff}, {"performance", test_performance},
        {"stall", test_stall},         {"snap", test_snap},     {"spin", test_spin},
        {"spin control space", test_spin_control_space},
        {"determinism", test_determinism}, {"advance", test_advance},
        {"governor", test_governor}, {"cg", test_cg}, {"wind", test_wind},
        {"balance", test_balance}, {"cures", test_cures}, {"biplane", test_biplane},
        {"autopilot", test_autopilot},
        {"stall turns in wind", test_stall_turn_wind},
    };
    for (auto& t : tests) {
        int before = g_failed;
        t.fn();
        std::printf("[%s] %s\n", g_failed == before ? " ok " : "FAIL", t.name);
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}

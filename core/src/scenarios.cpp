#include "f3a/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "f3a/trim.hpp"

namespace f3a {
Controls TestPilot::fly_level(const Simulator& sim, double dt) {
    Telemetry t = sim.telemetry();
    Controls c;
    double alt = -t.pos.z;
    double climb = -t.vel.z;

    double pitch_cmd = std::clamp(deg(2) + 0.02 * (target_alt - alt) - 0.06 * climb, deg(-15), deg(20));
    double pe = pitch_cmd - t.pitch;
    i_pitch = std::clamp(i_pitch + 1.5 * pe * dt, -0.6, 0.6);
    c.elevator = std::clamp(3.0 * pe - 0.35 * t.omega.y + i_pitch, -1.0, 1.0);

    double herr = wrap_pi(heading - t.yaw);
    double roll_cmd = std::clamp(1.2 * herr, deg(-25), deg(25));
    c.aileron = std::clamp(2.5 * (roll_cmd - t.roll) - 0.2 * t.omega.x, -1.0, 1.0);
    c.rudder = std::clamp(2.0 * t.beta - 0.3 * t.omega.z, -1.0, 1.0);

    double se = target_speed - t.airspeed;
    i_speed = std::clamp(i_speed + 0.05 * se * dt, -0.5, 0.5);
    c.throttle = std::clamp(0.4 + 0.08 * se + i_speed, 0.0, 1.0);
    return c;
}

namespace {
void tick(Simulator& sim, const Controls& c, const StepHook& hook) {
    sim.set_controls(c);
    sim.step(sim.fixed_dt);
    if (hook) hook(sim);
}

double world_yaw_rate(const Simulator& sim) {
    return sim.state().att.rotate(sim.state().omega).z;
}
}

LevelResult run_level(Simulator& sim, double speed, double seconds, const StepHook& hook) {
    TestPilot pilot;
    pilot.target_speed = speed;
    pilot.target_alt = -sim.state().pos.z;
    pilot.heading = sim.telemetry().yaw;
    const double dt = sim.fixed_dt;
    const int steps = static_cast<int>(seconds / dt);
    LevelResult r;
    int n = 0;
    for (int i = 0; i < steps; ++i) {
        Controls c = pilot.fly_level(sim, dt);
        tick(sim, c, hook);
        if (i > steps - static_cast<int>(2.0 / dt)) {
            Telemetry t = sim.telemetry();
            r.throttle += c.throttle;
            r.elevator += c.elevator;
            r.alpha += to_deg(t.alpha);
            r.alt_error += std::fabs(-t.pos.z - pilot.target_alt);
            r.airspeed += t.airspeed;
            ++n;
        }
    }
    if (n) {
        r.throttle /= n; r.elevator /= n; r.alpha /= n; r.alt_error /= n; r.airspeed /= n;
    }
    return r;
}

SnapResult run_snap(Simulator& sim, double speed, double hold, int dir, int elevator_sign,
                    const StepHook& hook, SnapInput input) {
    sim.reset_in_air({150, -120, -80}, deg(90), speed);
    TestPilot pilot;
    pilot.target_speed = speed;
    pilot.target_alt = 80;
    const double dt = sim.fixed_dt;
    Controls trim;
    for (int i = 0; i < static_cast<int>(5.0 / dt); ++i) {
        trim = pilot.fly_level(sim, dt);
        tick(sim, trim, hook);
    }

    auto flight_path_rate = [&]() {
        Vec3 w = sim.state().att.rotate(sim.state().omega);
        return to_deg(dot(w, normalized(sim.state().vel)));
    };

    SnapResult r;
    r.entry_speed = sim.telemetry().airspeed;
    const double no_lift = measure_handling(sim.aircraft()).ele_zero_lift;
    double peak_p = 0;
    std::vector<Vec3> rates;
    double began = -1, rolled = 0;
    auto follow = [&](double time) {
        double p = std::fabs(to_deg(sim.state().omega.x));
        if (began < 0 && p > 30) began = time;
        if (began >= 0) rolled += p * dt;
        if (r.first_turn < 0 && rolled >= 360) r.first_turn = time - began;
        r.top = std::max(r.top, p);
    };
    bool rolling = false;
    const int hold_steps = static_cast<int>(hold / dt);
    for (int i = 0; i < hold_steps; ++i) {
        Controls in;
        in.throttle = trim.throttle;
        bool unloaded = input.unload_time >= 0 && i * dt >= input.unload_time;
        in.elevator = no_lift + elevator_sign * (unloaded ? input.unload_elevator : input.elevator);
        in.flap = in.elevator * input.flap_mix;
        if (i * dt >= input.lead) {
            if (i * dt >= input.lead + input.aileron_delay) in.aileron = dir * input.aileron;
            in.rudder = dir * elevator_sign * input.rudder;
        }
        tick(sim, in, hook);
        Telemetry t = sim.telemetry();
        follow(i * dt);
        rates.push_back(t.omega);
        peak_p = std::max(peak_p, std::fabs(t.omega.x));
        double rate = flight_path_rate();
        r.peak_roll_rate = std::max(r.peak_roll_rate, std::fabs(rate));
        r.rotation += rate * dt;
        if (r.time_360 < 0 && std::fabs(r.rotation) >= 360) r.time_360 = (i + 1) * dt;
        r.peak_stall = std::max({r.peak_stall, t.stall_left, t.stall_right});
        r.peak_alpha = std::max(r.peak_alpha, std::fabs(to_deg(t.alpha)));
        r.peak_load = std::max(r.peak_load, std::fabs(t.load_factor));
        r.exit_speed = t.airspeed;
        if (!rolling && std::fabs(rate) > 90) rolling = true;
        if (!rolling) r.pitch_break_deg += to_deg(t.omega.y) * dt * elevator_sign;
        if (input.let_go > 0 && rolled >= input.let_go) break;
    }
    Vec3 mean;
    for (const Vec3& w : rates)
        if (std::fabs(w.x) > 0.5 * peak_p) mean += w;
    r.swing = to_deg(std::atan2(std::hypot(mean.y, mean.z), std::fabs(mean.x)));
    Controls neutral;
    neutral.throttle = trim.throttle;
    bool stopped = false;
    for (int i = 0; i < static_cast<int>(3.0 / dt); ++i) {
        tick(sim, neutral, hook);
        double rate = flight_path_rate();
        if (!stopped) {
            r.overshoot += rate * dt;
            if (std::fabs(rate) < 60) { stopped = true; r.time_to_stop = (i + 1) * dt; }
        }
        if (r.kept == 0) {
            follow((rates.size() + i) * dt);
            if (std::fabs(to_deg(sim.state().omega.x)) < 30) {
                r.kept = sim.telemetry().airspeed / r.entry_speed;
                r.turned = rolled;
            }
        }
    }
    if (!stopped) r.time_to_stop = 3.0;
    return r;
}

SpinResult run_spin(Simulator& sim, double spin_time, int dir, const StepHook& hook,
                    double aileron) {
    SpinInput in;
    in.aileron = aileron;
    return run_spin(sim, spin_time, dir, hook, in);
}

SpinResult run_spin(Simulator& sim, double spin_time, int dir, const StepHook& hook,
                    const SpinInput& input) {
    sim.reset_in_air({150, 0, -220}, deg(90), 20.0);
    TestPilot pilot;
    pilot.target_alt = 220;
    pilot.target_speed = 20;
    const double dt = sim.fixed_dt;
    for (int i = 0; i < static_cast<int>(2.0 / dt); ++i) tick(sim, pilot.fly_level(sim, dt), hook);

    for (int i = 0; i < static_cast<int>(12.0 / dt); ++i) {
        Controls c = pilot.fly_level(sim, dt);
        c.throttle = 0;
        tick(sim, c, hook);
        if (sim.telemetry().airspeed < 10.5) break;
    }

    SpinResult r;
    Controls pro;
    pro.throttle = input.throttle;
    pro.elevator = input.elevator;
    pro.flap = input.elevator * input.flap_mix;
    pro.rudder = dir;
    pro.aileron = dir * input.aileron;
    int steps = static_cast<int>(spin_time / dt);
    int avg_from = steps - static_cast<int>(3.0 / dt);
    int n = 0;
    for (int i = 0; i < steps; ++i) {
        tick(sim, pro, hook);
        if (i >= avg_from) {
            Telemetry t = sim.telemetry();
            r.turn_rate += std::fabs(to_deg(world_yaw_rate(sim)));
            r.sink_rate += t.vel.z;
            r.airspeed += t.airspeed;
            r.alpha += to_deg(t.alpha);
            r.nose += to_deg(t.pitch);
            r.stall += 0.5 * (t.stall_left + t.stall_right);
            r.stall_inner += std::max(t.stall_left, t.stall_right);
            ++n;
        }
    }
    if (n) {
        r.turn_rate /= n; r.sink_rate /= n; r.airspeed /= n; r.alpha /= n; r.stall /= n;
        r.stall_inner /= n;
        r.nose /= n;
        r.fall_per_turn = r.sink_rate * 360.0 / std::max(r.turn_rate, 1.0);
    }

    Controls neutral;
    neutral.rudder = dir * input.recovery_rudder;
    neutral.elevator = input.recovery_elevator;
    double turned = 0;
    double calm = 0;
    for (int i = 0; i < static_cast<int>(8.0 / dt); ++i) {
        tick(sim, neutral, hook);
        double yr = to_deg(world_yaw_rate(sim));
        turned += std::fabs(yr) * dt;
        calm = std::fabs(yr) < 30 ? calm + dt : 0;
        if (calm > 0.3) {
            r.recovered = true;
            r.recovery_time = (i + 1) * dt - calm;
            break;
        }
    }
    for (int i = 0; i < static_cast<int>(2.5 / dt); ++i) tick(sim, Controls{}, hook);
    r.exit_alpha = std::fabs(to_deg(sim.telemetry().alpha));
    r.recovery_turns = turned / 360.0;
    return r;
}
}

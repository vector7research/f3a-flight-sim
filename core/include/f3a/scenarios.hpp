// Scripted manoeuvres for the tests and the headless tool
#pragma once

#include <functional>
#include <string>

#include "f3a/sim.hpp"
#include "f3a/telemetry.hpp"

namespace f3a {
struct TestPilot {
    double target_alt = 60.0;
    double target_speed = 22.0;
    double heading = deg(90);
    double i_speed = 0, i_pitch = 0;
    Controls fly_level(const Simulator& sim, double dt);
};

struct LevelResult {
    double throttle = 0, elevator = 0, alpha = 0, alt_error = 0, airspeed = 0;
};

struct SnapInput {
    double elevator = 0.30;
    double rudder = 1.0;
    double aileron = 0.9;
    double lead = 0.0;       // s, elevator leads rudder/aileron
    double aileron_delay = 0.0;  // s, aileron follows the rudder by this much
    double unload_time = -1.0;
    double unload_elevator = 0.0;
    double flap_mix = 1.0;
    double let_go = 0.0;
};

struct SnapResult {
    double peak_roll_rate = 0;      // deg/s, about the flight path
    double rotation = 0;
    double time_360 = -1;
    double peak_stall = 0;          // max wing separated fraction (either side)
    double pitch_break_deg = 0;
    double peak_alpha = 0;          // deg, largest |alpha| during the input
    double peak_load = 0;
    double entry_speed = 0;         // m/s at the start of the input
    double exit_speed = 0;          // m/s when the sticks are released
    double time_to_stop = 0;
    double overshoot = 0;           // deg of roll after controls neutral
    double swing = 0;
    double top = 0;                 // deg/s
    double first_turn = -1;
    double kept = 0;
    double turned = 0;              // deg from start to stop
};

struct SpinInput {
    double elevator = 1.0;
    double flap_mix = 1.0;
    double aileron = 0.0;    // fraction, + = into the spin
    double throttle = 0.0;
    double recovery_rudder = 0.0;
    double recovery_elevator = 0.0;
};

struct SpinResult {
    double turn_rate = 0;
    double sink_rate = 0;    // m/s
    double airspeed = 0;     // m/s
    double alpha = 0;        // deg
    double nose = 0;         // deg of pitch, below the horizon is negative
    double fall_per_turn = 0;  // m
    double stall = 0;
    double stall_inner = 0;
    double exit_alpha = 0;
    double recovery_turns = 0;
    double recovery_time = 0;
    bool recovered = false;
};

using StepHook = std::function<void(const Simulator&)>;

LevelResult run_level(Simulator& sim, double speed, double seconds, const StepHook& hook = {});

SnapResult run_snap(Simulator& sim, double speed, double hold, int dir, int elevator_sign,
                    const StepHook& hook = {}, SnapInput input = {});

SpinResult run_spin(Simulator& sim, double spin_time, int dir, const StepHook& hook,
                    const SpinInput& input);
SpinResult run_spin(Simulator& sim, double spin_time, int dir, const StepHook& hook = {},
                    double aileron = 0.0);
}  // namespace f3a

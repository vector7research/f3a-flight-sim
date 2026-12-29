// Finds the sticks that hold steady flight
#pragma once

#include "f3a/sim.hpp"

namespace f3a {
struct TrimPoint {
    bool ok = false;
    double alpha = 0, beta = 0;                      // rad
    double aileron = 0, elevator = 0, rudder = 0;    // stick, -1..1, from the trimmed neutral
    double rpm = 0;
};

TrimPoint trim_level(const Aircraft& ac, double speed, double bank = 0.0);

constexpr double kCruise = 28.0;
bool trim_neutral(Aircraft& ac, double speed = kCruise);

struct Handling {
    double static_margin = 0;
    double ele_zero_lift = 0;
    double ele_per_accel = 0;
    double rud_per_accel = 0;
    double roll_per_stick = 0;
};
Handling measure_handling(const Aircraft& ac, double speed = 22.0);
}  // namespace f3a

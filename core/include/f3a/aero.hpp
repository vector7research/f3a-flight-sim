// Full-range section aerodynamics with Goman-Khrabrov dynamic stall
#pragma once

#include "f3a/aircraft.hpp"

namespace f3a {
struct SectionCoeffs {
    double cl = 0, cd = 0, cm = 0;
};

double static_attachment(const Airfoil& af, double alpha_eff);

double flap_effectiveness(double chord_fraction);

SectionCoeffs section_coeffs(const Airfoil& af, double alpha, double delta, double flap_tau,
                             double chord_fraction, double f, double aspect_ratio, double oswald);

double lift_slope_3d(double a2d, double aspect_ratio, double oswald);

inline double wrap_pi(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}
}  // namespace f3a

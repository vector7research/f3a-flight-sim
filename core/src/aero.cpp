#include "f3a/aero.hpp"

#include <cmath>

namespace f3a {
double lift_slope_3d(double a2d, double ar, double e) {
    double k = a2d / (kPi * ar * e);
    return a2d / (std::sqrt(1.0 + k * k) + k);
}

double flap_effectiveness(double cf) {
    if (cf <= 0) return 0;
    if (cf >= 1) return 1;
    double th = std::acos(2 * cf - 1);
    return 0.85 * (1.0 - (th - std::sin(th)) / kPi);
}

static double sigmoid(double x) { return 1.0 / (1.0 + std::exp(-x)); }

double static_attachment(const Airfoil& af, double a) {
    a = wrap_pi(a);
    if (std::fabs(a) > kPi / 2) return 0.0;
    double w = af.stall_width;
    double pos = sigmoid((af.alpha_stall_pos - a) / w);
    double neg = sigmoid((a - af.alpha_stall_neg) / w);
    return pos * neg;
}

SectionCoeffs section_coeffs(const Airfoil& af, double alpha, double delta, double tau,
                             double cf, double f, double ar, double e) {
    SectionCoeffs c;
    alpha = wrap_pi(alpha);

    constexpr double kControlRelief = 0.6;
    double ad = std::fabs(delta);
    if (alpha * delta < 0) ad = std::max(0.0, ad - kControlRelief * std::fabs(alpha));
    double eta = ad < deg(10) ? 1.0 : std::max(0.55, 1.0 - 0.45 * (ad - deg(10)) / deg(25));

    double a3 = lift_slope_3d(af.cl_alpha_2d, ar, e);
    double ae = alpha + tau * eta * delta - af.alpha0;
    double cl_att = (std::fabs(alpha) < kPi / 2) ? 0.5 * a3 * std::sin(2 * ae) : 0.0;
    double cd_att = cl_att * cl_att / (kPi * ar * e);
    double cm_att = af.cm0 - 0.55 * tau * eta * delta * (1.0 - cf);

    double as = alpha + cf * delta;
    double as_abs = std::fabs(as);
    double a_st = as >= 0 ? af.alpha_stall_pos : -af.alpha_stall_neg;
    double cl_st = 0.5 * a3 * std::sin(2 * a_st);
    double sin_as = std::sin(as);
    double cn_plate = af.cd90 * sin_as / (0.56 + 0.44 * std::fabs(sin_as));
    double cn_base = cn_plate;
    if (as_abs < kPi / 2) {
        double plateau = af.post_stall_cl_ratio * cl_st / std::cos(a_st);
        plateau *= std::min(1.0, as_abs / a_st);
        if (plateau > std::fabs(cn_plate)) cn_base = std::copysign(plateau, as);
    }
    double extra = 0;
    if (af.post_stall_slope != 0.0) {
        double a0 = a_st, a1 = a_st + af.post_stall_band, a2 = deg(50);
        if (as_abs > a0 && as_abs <= a1) extra = af.post_stall_slope * (as_abs - a0);
        else if (as_abs > a1 && as_abs < a2) extra = af.post_stall_slope * (a1 - a0) * (a2 - as_abs) / (a2 - a1);
        if (as < 0) extra = -extra;
    }
    double ctrl_sep = af.stalled_control_effectiveness * a3 * tau * eta * delta * std::cos(as);
    double cn = cn_base + extra + ctrl_sep;
    double cl_sep = cn * std::cos(as);
    double cd_sep = cn * std::sin(as);
    double cm_sep = -cn * 0.25 * std::fabs(std::sin(as)) - 0.1 * cf * std::sin(delta);

    c.cl = f * cl_att + (1 - f) * cl_sep;
    c.cd = af.cd0 + f * cd_att + (1 - f) * cd_sep + 0.25 * cf * delta * delta;
    c.cm = f * cm_att + (1 - f) * cm_sep;
    return c;
}
}

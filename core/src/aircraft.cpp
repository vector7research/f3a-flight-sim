#include "f3a/aircraft.hpp"

#include <algorithm>
#include <cmath>

#include "f3a/aero.hpp"

namespace f3a {
namespace {
double across(const Vec3& a, const Vec3& b) { return std::hypot(b.y - a.y, b.z - a.z); }
}

double Surface::span() const {
    double s = 0;
    for (size_t i = 1; i < sections.size(); ++i) s += across(sections[i - 1].le, sections[i].le);
    return s;
}

double Surface::area() const {
    double a = 0;
    for (size_t i = 1; i < sections.size(); ++i)
        a += 0.5 * (sections[i - 1].chord + sections[i].chord) * across(sections[i - 1].le, sections[i].le);
    return a;
}

Section Surface::at(double s) const {
    for (size_t i = 1; i < sections.size(); ++i) {
        const Section& a = sections[i - 1];
        const Section& b = sections[i];
        double d = across(a.le, b.le);
        if (s <= d || i + 1 == sections.size()) {
            double t = std::clamp(s / d, 0.0, 1.0);
            return {lerp(a.le, b.le, t), a.chord + (b.chord - a.chord) * t, a.hinge + (b.hinge - a.hinge) * t};
        }
        s -= d;
    }
    return sections.front();
}

Surface mirror_surface(const Surface& s, const std::string& name) {
    Surface m = s;
    m.name = name;
    for (auto& k : m.sections) k.le.y = -k.le.y;
    m.normal.y = -s.normal.y;
    if (m.control.channel == Channel::Aileron) m.control.sign = -s.control.sign;
    return m;
}

Airfoil wing_airfoil(double aspect_ratio, double thickness) {
    Airfoil a;
    a.cl_alpha_2d = 5.9;
    const double cl_max = 1.084 + 4.5 * (thickness - 0.105);
    const double slope = lift_slope_3d(a.cl_alpha_2d, aspect_ratio, 0.85);
    a.alpha_stall_pos = 0.5 * std::asin(std::min(2 * cl_max / slope, 1.0));
    a.alpha_stall_neg = -a.alpha_stall_pos;
    a.cd0 = 0.011;
    a.cd90 = 1.25;
    a.post_stall_cl_ratio = 0.75;
    a.post_stall_slope = -0.25;
    a.post_stall_band = deg(20);
    a.stalled_control_effectiveness = 0.55;
    return a;
}

Airfoil tail_airfoil() {
    Airfoil a;
    a.cl_alpha_2d = 5.7;
    a.alpha_stall_pos = deg(16);
    a.alpha_stall_neg = deg(-16);
    a.cd0 = 0.012;
    a.cd90 = 1.2;
    a.post_stall_cl_ratio = 0.9;
    a.post_stall_slope = 0.0;
    a.stalled_control_effectiveness = 0.5;
    return a;
}

Propulsion pattern_drive(bool contra, double diameter) {
    constexpr double kFitted = 0.52;
    const double r = contra ? 1.0 : 1.5;
    const double np = contra ? 2.0 : 1.0;
    const double k = kFitted / diameter;
    Propulsion p;
    p.contra = contra;
    p.rpm_ratio = r;
    p.diameter = diameter;
    p.ct0 = 0.125 * (2.0 / np) * std::pow(k, 4) / (r * r);
    p.cp0 = 0.083 * (2.0 / np) * std::pow(k, 5) / (r * r * r);
    p.j_zero = 1.1 * k / r;
    p.j_plateau = 0.5 * k / r;
    p.prop_inertia = contra ? 0.0025 : 0.0035;
    p.motor_stall_torque = 40.0 / r;
    p.motor_noload_rpm = 5200.0 * r;
    p.gov_max_rpm *= r;
    p.gov_spoolup *= r;
    return p;
}

void shift_cg(Aircraft& ac, double dx) {
    for (auto& sf : ac.surfaces)
        for (auto& k : sf.sections) k.le.x += dx;
    for (auto& st : ac.fuselage.stations) st.x += dx;
    ac.fuselage.side_cp_x += dx;
    ac.fuselage.top_cp_x += dx;
    ac.propulsion.position.x += dx;
    for (auto& g : ac.gear) g.position.x += dx;
    ac.mac_le += dx;
    ac.datum.x += dx;
}
}

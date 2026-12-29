// Aircraft definition: surfaces, body, propulsion, mass and gear
#pragma once

#include <array>
#include <string>
#include <vector>

#include "f3a/math.hpp"

namespace f3a {
enum class Channel { None = 0, Aileron, Elevator, Rudder };

struct Airfoil {
    double cl_alpha_2d = 5.9;          // per rad, section lift slope
    double alpha0 = 0.0;               // rad, zero-lift angle (0 = symmetric)
    double alpha_stall_pos = deg(13);  // rad, static stall onset, positive side
    double alpha_stall_neg = deg(-13); // rad, static stall onset, negative side
    double stall_width = deg(1.5);
    double cd0 = 0.011;                // profile drag
    double cd90 = 1.25;
    double cm0 = 0.0;
    double post_stall_cl_ratio = 0.65;
    double post_stall_slope = 0.0;
    double post_stall_band = deg(12);
    double stalled_control_effectiveness = 0.4;
    double gk_tau_sep = 3.0;
    double gk_tau_att = 9.0;
    double gk_tau2 = 3.0;       // alpha-rate lag (dynamic-stall overshoot)
    double flap_stall_shift = 0.5;
};

struct ControlSurface {
    Channel channel = Channel::None;
    double sign = 1.0;
    double max_deflection = deg(25);
    double span_start = 0.0;    // m from the root, along the span
    double span_end = 0.0;
    double effectiveness = 1.0;
};

struct Section {
    Vec3 le;                // leading edge, body frame, metres
    double chord = 0.3;
    double hinge = 0.0;
};

enum class SurfaceKind { Wing, Canalizer, Stab, Fin };

struct Surface {
    std::string name;
    SurfaceKind kind = SurfaceKind::Wing;
    int group = 0;
    std::vector<Section> sections;
    Vec3 normal{0, 0, -1};
    double incidence = 0.0;     // rad, leading edge rotated toward the normal
    int strips = 10;
    Airfoil airfoil;
    ControlSurface control;
    double aspect_ratio = 6.0;
    double oswald = 0.85;
    double span() const;        // m, root to tip, across the airflow
    double area() const;        // m^2, this half
    Section at(double s) const; // the section at a distance out from the root
};

struct FuselageStation {
    double x;       // body x of the station, metres
    double width;   // metres
    double height;  // metres
    double dz = 0;
};

struct Fuselage {
    std::vector<FuselageStation> stations;  // nose first
    double z_center = 0.0;          // body z of the fuselage centreline
    double cd_crossflow = 1.2;
    double cd_crossflow_vertical = 0.7;
    double cd_axial_area = 0.010;
    double side_lift_slope = 0.9;
    double side_cp_x = 0.15;        // body x of the side-force centre of pressure
    double top_lift_slope = 0.3;
    double top_cp_x = 0.30;
    double wing_interference_clbeta = 0.0;
};

enum class EscMode { Throttle, Governor };

struct Propulsion {
    Vec3 position{1.00, 0, 0};  // prop disk centre, body frame
    Vec3 axis{1, 0, 0};         // thrust axis (unit), body frame
    bool contra = true;         // two counter-rotating props on one gearbox
    double spin = 1.0;
    double diameter = 0.52;     // m
    double ct0 = 0.045;         // static thrust coefficient (per prop)
    double cp0 = 0.030;         // static power coefficient (per prop)
    double j_zero = 0.78;       // advance ratio at zero thrust
    double j_plateau = 0.0;
    double prop_eta_max = 0.8;
    double prop_inertia = 0.0015;  // kg m^2 per prop (incl. hub)
    double blade_area = 0.036;     // m^2 (2 props x 2 blades x ~0.26 m x 35 mm)
    double blade_drag_cd = 0.8;
    double motor_stall_torque = 16.0;  // N m at full throttle, zero rpm
    double motor_noload_rpm = 7600.0;  // prop rpm at full throttle, no load
    EscMode esc_mode = EscMode::Throttle;
    double esc_brake = 0.15;
    bool brake_on_stop = true;
    double gov_max_rpm = 4300.0;
    double gov_p = 0.38;               // D3 configurator "P gain" (default x0.38)
    double gov_i = 0.75;               // D3 configurator "I gain" (default x0.75)
    double gov_spoolup = 3500.0;
    double rpm_ratio = 1.0;
    double swirl_factor = 0.35;
    double normal_force_k = 0.012;
    double pfactor_k = 0.25;
    int num_props() const { return contra ? 2 : 1; }
};

struct Servo {
    double max_rate = deg(750);  // deg/s at the surface
};

struct GearPoint {
    Vec3 position;          // body frame contact point
    bool wheel = true;
    bool steerable = false; // tailwheel follows rudder
    double stiffness = 4000;  // N/m
    double damping = 90;      // N s/m
    double friction_roll = 0.05;
    double friction_side = 0.8;
};

struct Aircraft {
    std::string key;
    std::string name, maker;
    std::string note;                        // what is measured, published and estimated
    double mass = 4.8;                       // kg
    Mat3 inertia;                            // kg m^2, body frame about CG
    std::vector<Surface> surfaces;
    Fuselage fuselage;
    Propulsion propulsion;
    Servo servo;
    std::array<double, 3> neutral{0, 0, 0};
    std::vector<GearPoint> gear;
    double wing_area = 0.60;   // reference area, m^2 (all wings)
    double wing_span = 1.88;   // m
    double tail_arm = 1.05;    // m, wing AC to tail AC (downwash lag)
    double downwash_gain = 1.0;
    double mac = 0.35;         // m, mean aerodynamic chord of all wings
    double mac_le = 0.10;      // body x of its leading edge
    Vec3 datum{0.5, 0, 0};
    double cg_mac() const { return mac_le / mac; }
};

bool parse_airplane(const std::string& text, Aircraft& out, std::string* error = nullptr);
bool load_airplane(const std::string& path, Aircraft& out, std::string* error = nullptr);

void shift_cg(Aircraft& ac, double dx);

Surface mirror_surface(const Surface& s, const std::string& name);

Airfoil wing_airfoil(double aspect_ratio, double thickness);
Airfoil tail_airfoil();

Propulsion pattern_drive(bool contra, double diameter);
}  // namespace f3a

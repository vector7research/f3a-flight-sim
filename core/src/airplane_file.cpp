// Airplane definitions: one text file per airplane.
//
// One statement per line, millimetres, degrees, grams and kg m^2. The origin is the design's
// datum, the front face of the motor mount on the thrust line; x aft, y right, z up. (The
// flight model's own frame has its origin at the CG, x forward, z down: converted here.)
//
//   airplane KEY                     name NAME        maker MAKER       note TEXT
//   weight G                         cg X Z           inertia ROLL PITCH YAW PRODUCT
//   chord LE_X LENGTH                mean aerodynamic chord of all wings
//   drive single|contra DIAMETER X DOWN RIGHT         X: the middle of the props
//   surface NAME wing|canalizer|stab|fin GROUP INCIDENCE STRIPS ASPECT THICKNESS_PCT
//     cut X Y Z CHORD HINGE          leading edge, root to tip; HINGE: share of the chord behind it
//     control aileron|elevator|rudder THROW FROM TO   distances out from the root
//     twin NAME                      the same surface on the left side
//   body X TOP BOTTOM HALF_WIDTH     fuselage stations, nose to tail
//   wheel X Y Z main|tail            where it touches the ground
//   hard X Y Z                       structure that must not
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "f3a/aircraft.hpp"
#include "f3a/trim.hpp"

namespace f3a {
namespace {
constexpr double kElevatorEffect = 0.80;
constexpr double kRudderEffect = 1.0;
constexpr double kAileronEffect = 1.0;

std::string rest_of(std::istringstream& in) {
    std::string s;
    std::getline(in >> std::ws, s);
    return s;
}
}

bool load_airplane(const std::string& path, Aircraft& out, std::string* error) {
    std::ifstream file(path);
    std::stringstream text;
    if (file) text << file.rdbuf();
    std::string why = "cannot open";
    if (file && parse_airplane(text.str(), out, &why)) return true;
    if (error) *error = path + ": " + why;
    return false;
}

bool parse_airplane(const std::string& text, Aircraft& out, std::string* error) {
    std::istringstream file(text);
    auto fail = [&](const std::string& why) {
        if (error) *error = why;
        return false;
    };

    Aircraft ac;
    double cg_x = 0, cg_z = 0, chord_x = 0;
    bool have_cg = false;
    struct Twin { size_t of; std::string name; };
    std::vector<Twin> twins;
    struct Body { double x, top, bottom, half; };
    std::vector<Body> body;
    auto at = [&](double x, double y, double z) {
        return Vec3{(cg_x - x) / 1000, y / 1000, (cg_z - z) / 1000};
    };

    std::string line;
    int n = 0;
    while (std::getline(file, line)) {
        ++n;
        std::istringstream in(line);
        std::string what;
        if (!(in >> what) || what[0] == '#') continue;
        if (what != "airplane" && what != "name" && what != "maker" && what != "note" && what != "weight" &&
            what != "cg" && !have_cg)
            return fail("the CG must come before the shape");
        bool ok = true;
        if (what == "airplane") ok = bool(in >> ac.key);
        else if (what == "name") ac.name = rest_of(in);
        else if (what == "maker") ac.maker = rest_of(in);
        else if (what == "note") ac.note += (ac.note.empty() ? "" : " ") + rest_of(in);
        else if (what == "weight") { ok = bool(in >> ac.mass); ac.mass /= 1000; }
        else if (what == "cg") have_cg = ok = bool(in >> cg_x >> cg_z);
        else if (what == "inertia") {
            auto& m = ac.inertia.m;
            double p = 0;
            ok = bool(in >> m[0][0] >> m[1][1] >> m[2][2] >> p);
            m[0][2] = m[2][0] = -p;
        } else if (what == "chord") {
            ok = bool(in >> chord_x >> ac.mac);
            ac.mac /= 1000;
            ac.mac_le = (cg_x - chord_x) / 1000;
        } else if (what == "drive") {
            std::string kind;
            double d = 0, x = 0, down = 0, right = 0;
            ok = bool(in >> kind >> d >> x >> down >> right) && (kind == "single" || kind == "contra");
            if (ok) {
                ac.propulsion = pattern_drive(kind == "contra", d / 1000);
                double dn = deg(down), rt = deg(right);
                ac.propulsion.axis = {std::cos(dn) * std::cos(rt), std::sin(rt), std::sin(dn) * std::cos(rt)};
                ac.propulsion.position = at(x, -x * std::tan(rt), x * std::tan(dn));
            }
        } else if (what == "surface") {
            Surface s;
            std::string kind;
            double inc = 0, thick = 0;
            ok = bool(in >> s.name >> kind >> s.group >> inc >> s.strips >> s.aspect_ratio >> thick) && s.strips > 0;
            s.incidence = deg(inc);
            if (kind == "wing") { s.kind = SurfaceKind::Wing; s.airfoil = wing_airfoil(s.aspect_ratio, thick / 100); }
            else if (kind == "canalizer") { s.kind = SurfaceKind::Canalizer; s.airfoil = tail_airfoil(); }
            else if (kind == "stab") { s.kind = SurfaceKind::Stab; s.airfoil = tail_airfoil(); }
            else if (kind == "fin") {
                s.kind = SurfaceKind::Fin;
                s.normal = {0, -1, 0};
                s.airfoil = tail_airfoil();
                s.airfoil.alpha_stall_pos = deg(22);
                s.airfoil.alpha_stall_neg = deg(-22);
            } else ok = false;
            ac.surfaces.push_back(s);
        } else if (what == "cut" || what == "control" || what == "twin") {
            if (ac.surfaces.empty()) return fail("line " + std::to_string(n) + ": no surface yet");
            Surface& s = ac.surfaces.back();
            if (what == "cut") {
                Section k;
                double x = 0, y = 0, z = 0;
                ok = bool(in >> x >> y >> z >> k.chord >> k.hinge) && k.chord > 0;
                k.chord /= 1000;
                k.le = at(x, y, z);
                s.sections.push_back(k);
            } else if (what == "control") {
                std::string ch;
                auto& c = s.control;
                double throw_deg = 0;
                ok = bool(in >> ch >> throw_deg >> c.span_start >> c.span_end);
                c.max_deflection = deg(throw_deg);
                c.span_start /= 1000;
                c.span_end /= 1000;
                if (ch == "aileron") { c.channel = Channel::Aileron; c.sign = -1; c.effectiveness = kAileronEffect; }
                else if (ch == "elevator") { c.channel = Channel::Elevator; c.sign = -1; c.effectiveness = kElevatorEffect; }
                else if (ch == "rudder") { c.channel = Channel::Rudder; c.sign = 1; c.effectiveness = kRudderEffect; }
                else ok = false;
            } else twins.push_back({ac.surfaces.size() - 1, rest_of(in)});
        } else if (what == "body") {
            Body b{};
            ok = bool(in >> b.x >> b.top >> b.bottom >> b.half) && b.top > b.bottom;
            body.push_back(b);
        } else if (what == "wheel" || what == "hard") {
            double x = 0, y = 0, z = 0;
            std::string kind;
            ok = bool(in >> x >> y >> z) && (what == "hard" || bool(in >> kind));
            GearPoint g{at(x, y, z), what == "wheel"};
            if (kind == "tail") {
                g.steerable = true;
                g.stiffness = 2500;
                g.damping = 50;
            } else if (what == "hard") {
                g.stiffness = 8000;
                g.damping = 150;
                g.friction_roll = g.friction_side = 0.6;
            }
            ac.gear.push_back(g);
        } else return fail("line " + std::to_string(n) + ": unknown word " + what);
        if (!ok) return fail("line " + std::to_string(n) + ": " + line);
    }

    for (const auto& s : ac.surfaces)
        if (s.sections.size() < 2) return fail(s.name + " needs two cuts or more");
    for (const auto& t : twins) ac.surfaces.push_back(mirror_surface(ac.surfaces[t.of], t.name));
    if (ac.surfaces.empty() || body.size() < 2 || ac.gear.empty() || ac.key.empty() || !(ac.mass > 0) || !(ac.inertia.m[0][0] > 0))
        return fail("something is missing");
    ac.datum = at(0, 0, 0);

    double sw = 0, wing_ac = 0, ss = 0, stab_ac = 0;
    ac.wing_area = ac.wing_span = 0;
    for (const auto& s : ac.surfaces) {
        if (s.kind != SurfaceKind::Wing && s.kind != SurfaceKind::Stab) continue;
        double a = 0, ax = 0;
        const int k = 60;
        for (int i = 0; i < k; ++i) {
            Section c = s.at((i + 0.5) / k * s.span());
            a += c.chord;
            ax += c.chord * (c.le.x - 0.25 * c.chord);
        }
        double area = s.area();
        (s.kind == SurfaceKind::Wing ? sw : ss) += area;
        (s.kind == SurfaceKind::Wing ? wing_ac : stab_ac) += area * ax / a;
        if (s.kind == SurfaceKind::Wing) ac.wing_span = std::max(ac.wing_span, 2 * s.span());
    }
    if (!(sw > 0) || !(ss > 0)) return fail("no wing or no stab");
    ac.wing_area = sw;
    ac.tail_arm = wing_ac / sw - stab_ac / ss;

    Fuselage& f = ac.fuselage;
    double side = 0, mid = 0;
    for (size_t i = 0; i + 1 < body.size(); ++i) {
        double a = (body[i + 1].x - body[i].x) * (body[i].top - body[i].bottom + body[i + 1].top - body[i + 1].bottom) / 2;
        side += a;
        mid += a * (body[i].top + body[i].bottom + body[i + 1].top + body[i + 1].bottom) / 4;
    }
    f.z_center = (cg_z - mid / side) / 1000;
    for (const auto& b : body)
        f.stations.push_back({(cg_x - b.x) / 1000, 2 * b.half / 1000, (b.top - b.bottom) / 1000,
                              (cg_z - 0.5 * (b.top + b.bottom)) / 1000 - f.z_center});
    const double nose = f.stations.front().x, length = nose - f.stations.back().x;
    f.side_cp_x = nose - 0.25 * length;
    f.top_cp_x = nose - 0.19 * length;
    f.wing_interference_clbeta = 0;
    for (const auto& s : ac.surfaces) {
        if (s.kind != SurfaceKind::Wing) continue;
        Section r = s.at(0);
        double x = r.le.x - 0.25 * r.chord;
        size_t i = 0;
        while (i + 2 < f.stations.size() && f.stations[i + 1].x > x) ++i;
        const auto& st = f.stations[i];
        double below = r.le.z - (f.z_center + st.dz);
        below = std::clamp(below, -0.5 * st.height, 0.5 * st.height);
        double b = 2 * s.span();
        f.wing_interference_clbeta += s.area() / sw * 1.2 * std::sqrt(s.aspect_ratio) * below / b * (st.height + st.width) / b;
    }

    if (!trim_neutral(ac)) return fail("does not balance in level flight");
    out = std::move(ac);
    return true;
}
}

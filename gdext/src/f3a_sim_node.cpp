#include "f3a_sim_node.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/variant/basis.hpp>

namespace godot {
using f3a::Vec3;

namespace {
Basis to_godot_basis(const f3a::Quat& q) {
    Basis b;
    b.set_column(0, F3ASim::to_godot(q.rotate(Vec3{0, 1, 0})));
    b.set_column(1, F3ASim::to_godot(q.rotate(Vec3{0, 0, -1})));
    b.set_column(2, F3ASim::to_godot(q.rotate(Vec3{-1, 0, 0})));
    return b;
}
}

F3ASim::F3ASim()
    : sim_(std::make_unique<f3a::Simulator>(f3a::Aircraft{})) {}

String F3ASim::load_airplane(const String& path) {
    f3a::Aircraft ac;
    std::string error;
    const String text = FileAccess::get_file_as_string(path);
    if (text.is_empty()) return path + String(": cannot read");
    if (!f3a::parse_airplane(text.utf8().get_data(), ac, &error)) return path + String(": ") + String(error.c_str());
    base_ = ac;
    rebuild_aircraft();
    return String();
}

Dictionary F3ASim::get_airplane() const {
    const f3a::Aircraft& ac = sim_->aircraft();
    Dictionary d;
    d["key"] = String(ac.key.c_str());
    d["name"] = String::utf8(ac.name.c_str());
    d["maker"] = String::utf8(ac.maker.c_str());
    d["note"] = String::utf8(ac.note.c_str());
    d["weight_g"] = ac.mass * 1000.0;
    d["span"] = ac.wing_span;
    d["wing_area"] = ac.wing_area;
    d["contra"] = ac.propulsion.contra;
    d["prop_diameter"] = ac.propulsion.diameter;
    d["prop_axis"] = to_godot(ac.propulsion.axis);
    d["rpm_ratio"] = ac.propulsion.rpm_ratio;
    d["origin"] = to_godot(ac.datum);
    const auto& st = ac.fuselage.stations;
    d["length"] = st.empty() ? 0.0 : ac.propulsion.position.x - st.back().x;
    return d;
}

Dictionary F3ASim::get_balance() const {
    const f3a::Aircraft& ac = sim_->aircraft();
    Dictionary d;
    d["cg_mac"] = ac.cg_mac();
    d["mac"] = ac.mac;
    d["cg_mm"] = ac.datum.x * 1000.0;
    d["static_margin"] = f3a::measure_handling(ac).static_margin;
    return d;
}

void F3ASim::rebuild_aircraft() {
    f3a::Aircraft ac = base_;
    f3a::shift_cg(ac, cg_dx_);
    auto& p = ac.propulsion;
    p.esc_mode = esc_.esc_mode;
    p.esc_brake = esc_.esc_brake;
    p.brake_on_stop = esc_.brake_on_stop;
    p.gov_max_rpm = esc_.gov_max_rpm * p.rpm_ratio;
    p.gov_p = esc_.gov_p;
    p.gov_i = esc_.gov_i;
    p.gov_spoolup = esc_.gov_spoolup * p.rpm_ratio;
    sim_->set_aircraft(ac);
    ap_learn_ = true;
}

void F3ASim::set_cg_offset(double mm) {
    cg_dx_ = std::clamp(mm, -60.0, 60.0) / 1000.0;
    rebuild_aircraft();
}

void F3ASim::set_motor(const Dictionary& c) {
    if (c.has("governor")) esc_.esc_mode = bool(c["governor"]) ? f3a::EscMode::Governor : f3a::EscMode::Throttle;
    if (c.has("max_rpm")) esc_.gov_max_rpm = std::clamp(double(c["max_rpm"]), 1000.0, 5100.0);
    if (c.has("p_gain")) esc_.gov_p = std::max(0.0, double(c["p_gain"]));
    if (c.has("i_gain")) esc_.gov_i = std::max(0.0, double(c["i_gain"]));
    if (c.has("spoolup")) esc_.gov_spoolup = std::max(100.0, double(c["spoolup"]));
    if (c.has("brake_on_stop")) esc_.brake_on_stop = bool(c["brake_on_stop"]);
    if (c.has("brake")) esc_.esc_brake = std::clamp(double(c["brake"]), 0.0, 1.0);
    rebuild_aircraft();
}

Dictionary F3ASim::get_motor() const {
    Dictionary d;
    d["governor"] = esc_.esc_mode == f3a::EscMode::Governor;
    d["max_rpm"] = esc_.gov_max_rpm;
    d["p_gain"] = esc_.gov_p;
    d["i_gain"] = esc_.gov_i;
    d["spoolup"] = esc_.gov_spoolup;
    d["brake_on_stop"] = esc_.brake_on_stop;
    d["brake"] = esc_.esc_brake;
    d["noload_rpm"] = sim_->aircraft().propulsion.motor_noload_rpm;
    d["rpm_ratio"] = sim_->aircraft().propulsion.rpm_ratio;
    return d;
}

void F3ASim::set_wind_config(const Dictionary& c) {
    auto& e = sim_->environment();
    if (c.has("speed")) e.wind_speed = std::max(0.0, double(c["speed"]));
    if (c.has("from_deg")) e.wind_from = f3a::deg(double(c["from_deg"]));
    if (c.has("turbulence")) e.turbulence = std::max(0.0, double(c["turbulence"]));
    if (c.has("gustiness")) e.gustiness = std::clamp(double(c["gustiness"]), 0.0, 1.0);
    if (c.has("tree_wake")) e.tree_wake = bool(c["tree_wake"]);
    if (c.has("seed") && uint32_t(int64_t(c["seed"])) != e.seed) {
        e.seed = uint32_t(int64_t(c["seed"]));
        sim_->reset_wind();
    }
}

Dictionary F3ASim::get_wind_config() const {
    const f3a::Environment& e = std::as_const(*sim_).environment();
    Dictionary d;
    d["speed"] = e.wind_speed;
    d["from_deg"] = f3a::to_deg(e.wind_from);
    d["turbulence"] = e.turbulence;
    d["gustiness"] = e.gustiness;
    d["tree_wake"] = e.tree_wake;
    d["seed"] = int64_t(e.seed);
    return d;
}

Vector3 F3ASim::get_wind_at(const Vector3& g) const {
    return to_godot(sim_->wind_at_point(Vec3{-g.z, g.x, -g.y}));
}

F3ASim::~F3ASim() { recorder_.close(); }

void F3ASim::reset_ground() {
    sim_->reset_on_ground();
    alpha_ = 0;
}

void F3ASim::reset_air(double airspeed) {
    const auto& b = sim_->box();
    sim_->reset_in_air({b.distance, -b.distance * 0.8, -60.0}, f3a::deg(90), airspeed);
    alpha_ = 0;
}

void F3ASim::set_controls(double throttle, double aileron, double elevator, double rudder, double flap) {
    sim_->set_controls({throttle, aileron, elevator, rudder, flap});
}

double F3ASim::advance(double delta) {
    if (ap_active_ && ap_learn_) ap_.learn(sim_->aircraft());
    ap_learn_ = false;
    alpha_ = sim_->advance(delta, [this] {
        recorder_.sample(*sim_);
        if (ap_active_) {
            ap_controls_ = ap_.update(*sim_, sim_->fixed_dt);
            sim_->set_controls(ap_controls_);
            if (ap_.finished() || sim_->crashed()) ap_active_ = false;
        }
    });
    prop_angle_ = std::fmod(prop_angle_ + sim_->state().prop_omega * delta, 2 * f3a::kPi);
    return alpha_;
}

Transform3D F3ASim::get_transform() const {
    const auto& a = sim_->previous();
    const auto& b = sim_->state();
    Vec3 p = f3a::lerp(a.pos, b.pos, alpha_);
    f3a::Quat q = f3a::Quat::slerp(a.att, b.att, alpha_);
    return Transform3D(to_godot_basis(q), to_godot(p));
}

Dictionary F3ASim::get_telemetry() const {
    f3a::Telemetry t = sim_->telemetry();
    Dictionary d;
    d["time"] = t.time;
    d["position_box"] = Vector3(t.pos.x, t.pos.y, t.pos.z);
    d["altitude"] = -t.pos.z;
    d["airspeed"] = t.airspeed;
    d["groundspeed"] = norm(t.vel);
    d["climb"] = -t.vel.z;
    d["alpha"] = f3a::to_deg(t.alpha);
    d["beta"] = f3a::to_deg(t.beta);
    d["roll"] = f3a::to_deg(t.roll);
    d["pitch"] = f3a::to_deg(t.pitch);
    d["yaw"] = f3a::to_deg(t.yaw);
    d["rates"] = Vector3(f3a::to_deg(t.omega.x), f3a::to_deg(t.omega.y), f3a::to_deg(t.omega.z));
    d["load_factor"] = t.load_factor;
    d["rpm"] = t.rpm;
    d["thrust"] = t.thrust;
    d["rpm_target"] = t.rpm_target;
    d["wind_speed"] = std::hypot(t.wind.x, t.wind.y);
    d["wind_vertical"] = -t.wind.z;
    d["wind_from_deg"] = std::hypot(t.wind.x, t.wind.y) > 0.01 ? f3a::to_deg(std::atan2(-t.wind.y, -t.wind.x)) : 0.0;
    d["cg_offset_mm"] = cg_dx_ * 1000.0;
    d["stall_left"] = t.stall_left;
    d["stall_right"] = t.stall_right;
    d["stall_tail"] = t.stall_tail;
    d["on_ground"] = t.on_ground;
    d["crashed"] = t.crashed;
    d["in_box"] = t.box.inside;
    d["out_left"] = t.box.out_left;
    d["out_right"] = t.box.out_right;
    d["out_top"] = t.box.out_top;
    d["behind"] = t.box.behind;
    d["azimuth"] = f3a::to_deg(t.box.azimuth);
    d["elevation"] = f3a::to_deg(t.box.elevation);
    d["range"] = t.box.range;
    return d;
}

Vector4 F3ASim::get_control_deflections() const {
    const auto& s = sim_->state().servo;
    return Vector4(s[0], s[1], s[2], s[3]);
}

bool F3ASim::is_crashed() const { return sim_->crashed(); }

PackedVector3Array F3ASim::get_box_segments() const {
    PackedVector3Array out;
    for (const auto& v : f3a::box_frame_segments(sim_->box())) out.push_back(to_godot(v));
    return out;
}

Dictionary F3ASim::get_box_config() const {
    const auto& b = sim_->box();
    Dictionary d;
    d["distance"] = b.distance;
    d["lateral_limit"] = f3a::to_deg(b.lateral_limit);
    d["upper_limit"] = f3a::to_deg(b.upper_limit);
    d["pilot_eye_height"] = b.pilot_eye_height;
    d["runway_offset"] = b.runway_offset;
    d["runway_length"] = b.runway_length;
    d["runway_width"] = b.runway_width;
    return d;
}

void F3ASim::set_wind(double speed, double from_deg, double turbulence) {
    auto& e = sim_->environment();
    e.wind_speed = speed;
    e.wind_from = f3a::deg(from_deg);
    e.turbulence = turbulence;
}

bool F3ASim::autopilot_load(const String& csv_path) {
    return ap_.parse(FileAccess::get_file_as_string(csv_path).utf8().get_data());
}

void F3ASim::autopilot_start(double ref_time) {
    if (!ap_.loaded()) return;
    ap_.start(*sim_, ref_time);
    ap_controls_ = {};
    ap_active_ = true;
    ap_learn_ = false;
    alpha_ = 0;
}

void F3ASim::autopilot_stop() { ap_active_ = false; }

Dictionary F3ASim::get_autopilot_status() const {
    Dictionary d;
    d["active"] = ap_active_;
    d["finished"] = ap_.finished();
    d["figure"] = ap_.figure();
    d["name"] = String(ap_.figure_name().c_str());
    d["phase"] = String(ap_.phase());
    d["ref_time"] = ap_.ref_time();
    d["cross_track"] = ap_.cross_track();
    d["figures"] = int64_t(ap_.figures().size());
    d["next"] = ap_.next_figure();
    d["next_name"] = String(ap_.figure_name(ap_.next_figure()).c_str());
    return d;
}

Array F3ASim::get_reference_figures() const {
    Array out;
    for (const auto& f : ap_.figures()) {
        Dictionary d;
        d["number"] = f.number;
        d["t0"] = f.t0;
        d["t1"] = f.t1;
        d["name"] = String(f.name.c_str());
        out.push_back(d);
    }
    return out;
}

Dictionary F3ASim::get_reference_path(double t0, double t1, double step) const {
    PackedVector3Array pts;
    PackedFloat32Array roll;
    PackedInt32Array kind;
    if (ap_.loaded() && step > 0)
        for (double t = t0; t <= t1; t += step) {
            f3a::RefSample s = ap_.sample_at(t);
            pts.push_back(to_godot(s.pos));
            roll.push_back(float(std::fabs(s.rates.x)));
            kind.push_back(s.kind);
        }
    Dictionary d;
    d["points"] = pts;
    d["roll"] = roll;
    d["kind"] = kind;
    return d;
}

Transform3D F3ASim::get_reference_pose(double t) const {
    if (!ap_.loaded()) return Transform3D();
    f3a::RefSample s = ap_.sample_at(t);
    return Transform3D(to_godot_basis(s.att), to_godot(s.pos));
}

Vector4 F3ASim::get_autopilot_controls() const {
    return Vector4(ap_controls_.aileron, ap_controls_.elevator, ap_controls_.rudder, ap_controls_.throttle);
}

bool F3ASim::start_recording(const String& path) {
    return recorder_.open(path.utf8().get_data(), sim_->aircraft().name);
}

void F3ASim::stop_recording() { recorder_.close(); }

bool F3ASim::is_recording() const { return recorder_.is_open(); }

void F3ASim::_bind_methods() {
    ClassDB::bind_method(D_METHOD("reset_ground"), &F3ASim::reset_ground);
    ClassDB::bind_method(D_METHOD("reset_air", "airspeed"), &F3ASim::reset_air);
    ClassDB::bind_method(D_METHOD("set_controls", "throttle", "aileron", "elevator", "rudder", "flap"),
                         &F3ASim::set_controls, DEFVAL(0.0));
    ClassDB::bind_method(D_METHOD("advance", "delta"), &F3ASim::advance);
    ClassDB::bind_method(D_METHOD("get_transform"), &F3ASim::get_transform);
    ClassDB::bind_method(D_METHOD("get_telemetry"), &F3ASim::get_telemetry);
    ClassDB::bind_method(D_METHOD("get_control_deflections"), &F3ASim::get_control_deflections);
    ClassDB::bind_method(D_METHOD("get_prop_angle"), &F3ASim::get_prop_angle);
    ClassDB::bind_method(D_METHOD("is_crashed"), &F3ASim::is_crashed);
    ClassDB::bind_method(D_METHOD("load_airplane", "path"), &F3ASim::load_airplane);
    ClassDB::bind_method(D_METHOD("get_airplane"), &F3ASim::get_airplane);
    ClassDB::bind_method(D_METHOD("get_balance"), &F3ASim::get_balance);
    ClassDB::bind_method(D_METHOD("get_box_segments"), &F3ASim::get_box_segments);
    ClassDB::bind_method(D_METHOD("get_box_config"), &F3ASim::get_box_config);
    ClassDB::bind_method(D_METHOD("set_wind", "speed", "from_deg", "turbulence"), &F3ASim::set_wind);
    ClassDB::bind_method(D_METHOD("set_wind_config", "config"), &F3ASim::set_wind_config);
    ClassDB::bind_method(D_METHOD("get_wind_config"), &F3ASim::get_wind_config);
    ClassDB::bind_method(D_METHOD("get_wind_at", "position"), &F3ASim::get_wind_at);
    ClassDB::bind_method(D_METHOD("set_cg_offset", "mm"), &F3ASim::set_cg_offset);
    ClassDB::bind_method(D_METHOD("get_cg_offset"), &F3ASim::get_cg_offset);
    ClassDB::bind_method(D_METHOD("set_motor", "config"), &F3ASim::set_motor);
    ClassDB::bind_method(D_METHOD("autopilot_load", "csv_path"), &F3ASim::autopilot_load);
    ClassDB::bind_method(D_METHOD("autopilot_start", "ref_time"), &F3ASim::autopilot_start);
    ClassDB::bind_method(D_METHOD("autopilot_stop"), &F3ASim::autopilot_stop);
    ClassDB::bind_method(D_METHOD("autopilot_active"), &F3ASim::autopilot_active);
    ClassDB::bind_method(D_METHOD("get_autopilot_status"), &F3ASim::get_autopilot_status);
    ClassDB::bind_method(D_METHOD("get_autopilot_controls"), &F3ASim::get_autopilot_controls);
    ClassDB::bind_method(D_METHOD("get_reference_figures"), &F3ASim::get_reference_figures);
    ClassDB::bind_method(D_METHOD("get_reference_path", "t0", "t1", "step"), &F3ASim::get_reference_path);
    ClassDB::bind_method(D_METHOD("get_reference_pose", "t"), &F3ASim::get_reference_pose);
    ClassDB::bind_method(D_METHOD("get_motor"), &F3ASim::get_motor);
    ClassDB::bind_method(D_METHOD("start_recording", "path"), &F3ASim::start_recording);
    ClassDB::bind_method(D_METHOD("stop_recording"), &F3ASim::stop_recording);
    ClassDB::bind_method(D_METHOD("is_recording"), &F3ASim::is_recording);
}
}

// F3ASim: the flight model as a Godot class
#pragma once

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/packed_vector3_array.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector4.hpp>

#include <memory>

#include "f3a/autopilot.hpp"
#include "f3a/sim.hpp"
#include "f3a/telemetry.hpp"

namespace godot {
class F3ASim : public RefCounted {
    GDCLASS(F3ASim, RefCounted)

public:
    F3ASim();
    ~F3ASim() override;

    void reset_ground();
    void reset_air(double airspeed);
    void set_controls(double throttle, double aileron, double elevator, double rudder, double flap = 0.0);
    double advance(double delta);

    Transform3D get_transform() const;   // interpolated, Godot world frame
    Dictionary get_telemetry() const;
    Vector4 get_control_deflections() const;  // radians: aileron, elevator, rudder, flap
    double get_prop_angle() const { return prop_angle_; }
    bool is_crashed() const;

    String load_airplane(const String& path);
    Dictionary get_airplane() const;
    Dictionary get_balance() const;
    PackedVector3Array get_box_segments() const;
    Dictionary get_box_config() const;

    void set_wind(double speed, double from_deg, double turbulence);
    void set_wind_config(const Dictionary& cfg);
    Dictionary get_wind_config() const;
    Vector3 get_wind_at(const Vector3& godot_pos) const;  // m/s, Godot frame

    void set_cg_offset(double mm);
    double get_cg_offset() const { return cg_dx_ * 1000.0; }
    void set_motor(const Dictionary& cfg);
    Dictionary get_motor() const;
    bool autopilot_load(const String& csv_path);
    void autopilot_start(double ref_time);   // 0 = from the take-off
    void autopilot_stop();
    bool autopilot_active() const { return ap_active_; }
    Dictionary get_autopilot_status() const;
    Vector4 get_autopilot_controls() const;
    Array get_reference_figures() const;
    Dictionary get_reference_path(double t0, double t1, double step) const;
    Transform3D get_reference_pose(double t) const;
    bool start_recording(const String& path);
    void stop_recording();
    bool is_recording() const;

    static Vector3 to_godot(const f3a::Vec3& v) { return Vector3(v.y, -v.z, -v.x); }

protected:
    static void _bind_methods();

private:
    void rebuild_aircraft();

    std::unique_ptr<f3a::Simulator> sim_;
    f3a::Aircraft base_;
    f3a::Propulsion esc_;   // ESC settings applied on top of base_
    double cg_dx_ = 0;
    f3a::Autopilot ap_;
    bool ap_active_ = false;
    bool ap_learn_ = false;   // the airplane changed under the autopilot
    f3a::Controls ap_controls_;
    f3a::TelemetryRecorder recorder_;
    double alpha_ = 0;
    double prop_angle_ = 0;
};
}  // namespace godot

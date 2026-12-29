#include "f3a/telemetry.hpp"

namespace f3a {
bool TelemetryRecorder::open(const std::string& path, const std::string& aircraft_name) {
    close();
    file_ = std::fopen(path.c_str(), "w");
    if (!file_) return false;
    std::fprintf(file_, "# f3a-sim telemetry v%d\n", kTelemetryFormatVersion);
    std::fprintf(file_, "# aircraft: %s\n", aircraft_name.c_str());
    std::fprintf(file_,
                 "# frame: box (origin pilot feet, x out to box, y right along flight line, z down)\n");
    std::fprintf(file_,
                 "t,x,y,z,alt,vx,vy,vz,roll,pitch,yaw,qw,qx,qy,qz,p,q,r,airspeed,alpha,beta,nz,"
                 "throttle,ail,ele,rud,servo_ail,servo_ele,servo_rud,rpm,thrust,stall_l,stall_r,"
                 "stall_tail,azimuth,elevation,in_box,on_ground,crashed\n");
    next_time_ = -1;
    return true;
}

void TelemetryRecorder::close() {
    if (file_) std::fclose(file_);
    file_ = nullptr;
}

void TelemetryRecorder::sample(const Simulator& sim) {
    if (!file_) return;
    double t = sim.state().time;
    if (next_time_ < 0) next_time_ = t;
    if (t + 1e-9 < next_time_) return;
    next_time_ += interval;
    if (next_time_ < t) next_time_ = t + interval;
    write(sim);
}

void TelemetryRecorder::write(const Simulator& sim) {
    if (!file_) return;
    Telemetry m = sim.telemetry();
    const Quat& q = sim.state().att;
    std::fprintf(file_,
                 "%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.5f,%.5f,%.5f,%.5f,"
                 "%.2f,%.2f,%.2f,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
                 "%.0f,%.2f,%.3f,%.3f,%.3f,%.2f,%.2f,%d,%d,%d\n",
                 m.time, m.pos.x, m.pos.y, m.pos.z, -m.pos.z, m.vel.x, m.vel.y, m.vel.z,
                 to_deg(m.roll), to_deg(m.pitch), to_deg(m.yaw), q.w, q.x, q.y, q.z,
                 to_deg(m.omega.x), to_deg(m.omega.y), to_deg(m.omega.z), m.airspeed,
                 to_deg(m.alpha), to_deg(m.beta), m.load_factor, m.controls.throttle,
                 m.controls.aileron, m.controls.elevator, m.controls.rudder, to_deg(m.servo[0]),
                 to_deg(m.servo[1]), to_deg(m.servo[2]), m.rpm, m.thrust, m.stall_left,
                 m.stall_right, m.stall_tail, to_deg(m.box.azimuth), to_deg(m.box.elevation),
                 m.box.inside ? 1 : 0, m.on_ground ? 1 : 0, m.crashed ? 1 : 0);
}
}

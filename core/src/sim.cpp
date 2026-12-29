#include "f3a/sim.hpp"

#include <algorithm>
#include <cmath>

namespace f3a {
namespace {
double max_deflection_for(const Aircraft& ac, Channel ch) {
    for (const auto& s : ac.surfaces)
        if (s.control.channel == ch) return s.control.max_deflection;
    return 0.0;
}

int channel_index(Channel ch) {
    switch (ch) {
        case Channel::Aileron: return 0;
        case Channel::Elevator: return 1;
        case Channel::Rudder: return 2;
        default: return -1;
    }
}

double move_toward(double v, double target, double max_step) {
    double d = target - v;
    if (d > max_step) return v + max_step;
    if (d < -max_step) return v - max_step;
    return target;
}
}

Simulator::Simulator(Aircraft aircraft, Environment env, BoxConfig box)
    : ac_(std::move(aircraft)), env_(env), box_(box) {
    inertia_inv_ = ac_.inertia.inverse();
    build_strips();
    wind_.reset(env_);
    reset_on_ground();
}

void Simulator::set_aircraft(Aircraft aircraft) {
    std::vector<Strip> old = strips_;
    ac_ = std::move(aircraft);
    inertia_inv_ = ac_.inertia.inverse();
    build_strips();
    if (old.size() == strips_.size())
        for (size_t i = 0; i < old.size(); ++i) {
            strips_[i].f = old[i].f;
            strips_[i].alpha_prev = old[i].alpha_prev;
            strips_[i].alpha_valid = old[i].alpha_valid;
            strips_[i].gamma = old[i].gamma;
        }
}

void Simulator::build_strips() {
    strips_.clear();
    const Vec3 xb{1, 0, 0};
    for (int si = 0; si < static_cast<int>(ac_.surfaces.size()); ++si) {
        const Surface& s = ac_.surfaces[si];
        const double span = s.span(), ds = span / s.strips;
        double w = 0, ws = 0, wss = 0, wx = 0, wsx = 0;
        for (int i = 0; i < 100; ++i) {
            double t = (i + 0.5) / 100 * span;
            Section k = s.at(t);
            double x = k.le.x - 0.25 * k.chord, c = k.chord;
            w += c; ws += c * t; wss += c * t * t; wx += c * x; wsx += c * t * x;
        }
        const double slope = (w * wsx - ws * wx) / (w * wss - ws * ws);
        const Vec3 root = s.sections.front().le, tip = s.sections.back().le;
        const Vec3 out = normalized(Vec3{0, tip.y - root.y, tip.z - root.z});
        Vec3 es = normalized(out + xb * slope);
        Vec3 c0 = normalized(xb - es * dot(xb, es));
        double cos_sweep = dot(c0, xb);
        Vec3 n0 = s.normal - es * dot(s.normal, es) - c0 * dot(s.normal, c0);
        n0 = normalized(n0);
        double ci = std::cos(s.incidence), sn = std::sin(s.incidence);
        Vec3 ec = c0 * ci + n0 * sn;
        Vec3 en = n0 * ci - c0 * sn;
        const bool starts_left = dot(out, cross(ec, en)) > 0;
        for (int i = 0; i < s.strips; ++i) {
            Strip st;
            st.surface = si;
            const int k = 12;
            double chord = 0, hinge = 0, on = 0;
            Vec3 pos;
            for (int j = 0; j < k; ++j) {
                double t = (i + (j + 0.5) / k) * ds;
                Section c = s.at(t);
                chord += c.chord;
                pos += (c.le - xb * (0.25 * c.chord)) * c.chord;
                if (s.control.channel != Channel::None && t >= s.control.span_start && t <= s.control.span_end) {
                    on += c.chord;
                    hinge += c.hinge * c.chord;
                }
            }
            st.pos = pos / chord;
            st.control = on / chord;
            st.hinge = on > 0 ? std::clamp(hinge / on, 0.0, 1.0) : 0.0;
            chord /= k;
            st.ec = ec;
            st.en = en;
            st.chord = chord * cos_sweep;
            st.area = chord * ds;
            Section a = s.at(i * ds), b = s.at((i + 1) * ds);
            Vec3 qa = a.le - xb * (0.25 * a.chord), qb = b.le - xb * (0.25 * b.chord);
            st.left = starts_left ? qa : qb;
            st.right = starts_left ? qb : qa;
            strips_.push_back(st);
        }
    }
    build_interference();
}

Vec3 horseshoe(const Vec3& p, const Vec3& left, const Vec3& right) {
    constexpr double kCore2 = 0.03 * 0.03;
    const Vec3 aft{-1, 0, 0};
    auto ray = [&](const Vec3& a, const Vec3& d) {
        Vec3 r = p - a;
        Vec3 c = cross(d, r);
        double h2 = dot(c, c) + kCore2;
        return c * ((1.0 + dot(d, r) / std::sqrt(dot(r, r) + kCore2)) / (4 * kPi * h2));
    };
    Vec3 r1 = p - left, r2 = p - right, l = right - left, c = cross(l, r1);
    double n1 = std::sqrt(dot(r1, r1) + kCore2), n2 = std::sqrt(dot(r2, r2) + kCore2);
    double h2 = dot(c, c) + kCore2 * dot(l, l);
    Vec3 bound = c * ((dot(l, r1) / n1 - dot(l, r2) / n2) / (4 * kPi * h2));
    return ray(right, aft) + bound - ray(left, aft);
}

void Simulator::build_interference() {
    influence_.clear();
    induced_.assign(strips_.size(), Vec3{});
    bend_.assign(strips_.size(), 0.0);
    auto lifts = [&](const Strip& st) {
        SurfaceKind k = ac_.surfaces[st.surface].kind;
        return k == SurfaceKind::Wing || k == SurfaceKind::Canalizer;
    };
    auto group = [&](const Strip& st) { return ac_.surfaces[st.surface].group; };
    int groups = 0;
    for (const auto& st : strips_) if (lifts(st)) groups = std::max(groups, group(st) + 1);
    for (int i = 0; i < static_cast<int>(strips_.size()); ++i) {
        if (!lifts(strips_[i])) continue;
        const Strip& on = strips_[i];
        Vec3 aft = on.pos - on.ec * (0.5 * on.chord);
        for (int j = 0; j < static_cast<int>(strips_.size()); ++j) {
            const Strip& from = strips_[j];
            if (!lifts(from) || group(from) == group(on)) continue;
            Vec3 k = horseshoe(on.pos, from.left, from.right);
            influence_.push_back({i, j, k, dot(horseshoe(aft, from.left, from.right) - k, on.en)});
        }
    }
    group_downwash_.assign(groups, 0.0);
    double area = 0;
    for (const auto& t : strips_) {
        if (ac_.surfaces[t.surface].kind != SurfaceKind::Stab) continue;
        Vec3 p = t.pos - t.ec * (0.5 * t.chord);
        for (const auto& st : strips_)
            if (lifts(st)) group_downwash_[group(st)] += t.area * horseshoe(p, st.left, st.right).z * 0.5 * st.chord;
        area += t.area;
    }
    for (double& e : group_downwash_) e *= ac_.downwash_gain / std::max(area, 1e-9);
}

void Simulator::reset_on_ground(double y, double heading) {
    const GearPoint* front = nullptr;
    const GearPoint* rear = nullptr;
    for (const auto& g : ac_.gear) {
        if (!g.wheel) continue;
        if (!front || g.position.x > front->position.x) front = &g;
        if (!rear || g.position.x < rear->position.x) rear = &g;
    }
    double theta = 0, zcg = -0.3;
    if (front && rear && front != rear) {
        theta = std::atan2(front->position.z - rear->position.z,
                           front->position.x - rear->position.x);
        zcg = front->position.x * std::sin(theta) - front->position.z * std::cos(theta);
    }
    s_ = RigidState{};
    s_.pos = {box_.runway_offset, y, zcg - 0.002};
    s_.att = Quat::from_euler(0, theta, heading);
    for (auto& st : strips_) { st.f = 1.0; st.alpha_valid = false; st.gamma = 0; }
    downwash_ = 0;
    crashed_ = false;
    accumulator_ = 0;
    prev_ = s_;
}

void Simulator::reset_in_air(const Vec3& pos, double heading, double airspeed) {
    s_ = RigidState{};
    s_.pos = pos;
    s_.att = Quat::from_euler(0, deg(2.5), heading);
    s_.vel = Vec3{std::cos(heading), std::sin(heading), 0} * airspeed;
    const double cruise = 3200.0 * ac_.propulsion.rpm_ratio;
    s_.prop_omega = cruise * 2 * kPi / 60.0;
    s_.gov_target = cruise;
    s_.esc_duty = cruise / ac_.propulsion.motor_noload_rpm;
    for (auto& st : strips_) { st.f = 1.0; st.alpha_valid = false; st.gamma = 0; }
    downwash_ = 0;
    crashed_ = false;
    accumulator_ = 0;
    prev_ = s_;
}

Vec3 Simulator::wind_at(const Vec3& p) const { return wind_.at(env_, p); }

void Simulator::update_esc(double dt) {
    const Propulsion& pr = ac_.propulsion;
    const double thr = std::clamp(controls_.throttle, 0.0, 1.0);
    if (pr.esc_mode != EscMode::Governor) {
        s_.gov_target = 0;
        s_.gov_int = 0;
        s_.esc_duty = thr;
        return;
    }
    const double cmd = thr * pr.gov_max_rpm;
    s_.gov_target = move_toward(s_.gov_target, cmd, pr.gov_spoolup * dt);
    if (s_.gov_target <= 1.0 && cmd <= 0.0) {
        s_.gov_int = 0;
        s_.esc_duty = 0;
        return;
    }
    const double rpm = s_.prop_omega * 60.0 / (2 * kPi);
    const double e = (s_.gov_target - rpm) / pr.gov_max_rpm;
    const double kp = 4.0 * pr.gov_p, ki = 4.0 * pr.gov_i;
    const double ff = s_.gov_target / pr.motor_noload_rpm;
    double u = ff + kp * e + s_.gov_int;
    if (!((u >= 1.0 && e > 0) || (u <= 0.0 && e < 0)))
        s_.gov_int = std::clamp(s_.gov_int + ki * e * dt, -0.5, 0.5);
    s_.esc_duty = std::clamp(ff + kp * e + s_.gov_int, 0.0, 1.0);
}

Simulator::Forces Simulator::compute_forces(double dt) {
    Forces out;
    const double rho = env_.air_density;
    const Quat& q = s_.att;
    const Vec3 w = s_.omega;
    const Vec3 v_body = q.inv_rotate(s_.vel);
    const Vec3 wind_body = q.inv_rotate(wind_at(s_.pos));
    const Vec3 va = v_body - wind_body;
    const double airspeed = norm(va);
    Vec3 dw_dx{}, dw_dy{}, dw_dz{};
    bool gusty = wind_.sigmas(env_, -s_.pos.z).z > 0;
    if (gusty) {
        const double hx = 0.8, hy = 0.9, hz = 0.35;
        auto diff = [&](const Vec3& axis, double h) {
            Vec3 d = q.rotate(axis) * h;
            return q.inv_rotate(wind_at(s_.pos + d) - wind_at(s_.pos - d)) / (2 * h);
        };
        dw_dx = diff({1, 0, 0}, hx);
        dw_dy = diff({0, 1, 0}, hy);
        dw_dz = diff({0, 0, 1}, hz);
    }
    auto gust = [&](const Vec3& r) { return dw_dx * r.x + dw_dy * r.y + dw_dz * r.z; };

    Vec3 F, M;

    const Propulsion& pr = ac_.propulsion;
    const Vec3 a = normalized(pr.axis);
    const Vec3 rp = pr.position;
    const Vec3 vap = va + cross(w, rp) - gust(rp);
    const double v_ax = std::max(0.0, dot(vap, a));
    const double D = pr.diameter, R = D / 2, A = kPi * R * R;
    const int np = pr.num_props();
    const double n = s_.prop_omega / (2 * kPi);
    double T1;
    if (pr.j_plateau > 0.0 && n > 1e-3) {
        const double J = v_ax / (n * D);
        const double ct = J <= pr.j_plateau ? pr.ct0
                                            : pr.ct0 * (pr.j_zero - J) / (pr.j_zero - pr.j_plateau);
        T1 = rho * std::pow(D, 4) * n * n * ct;
    } else {
        T1 = rho * std::pow(D, 4) * pr.ct0 * n * (n - v_ax / (pr.j_zero * D));
    }
    double Q1 = rho * std::pow(D, 5) * pr.cp0 *
                (n * n - 0.8 * v_ax * v_ax / (pr.j_zero * pr.j_zero * D * D)) / (2 * kPi);
    if (pr.j_plateau > 0.0 && n > 1e-3 && T1 > 0.0) {
        Q1 = std::max(Q1, T1 * v_ax / (pr.prop_eta_max * 2 * kPi * n));
    }
    double T = np * T1;
    if (v_ax > 0.5) {
        double n_zero = v_ax / (pr.j_zero * D);
        double held = std::clamp(1.0 - n / n_zero, 0.0, 1.0);
        T -= 0.5 * rho * v_ax * v_ax * pr.blade_area * pr.blade_drag_cd * held;
    }
    out.thrust = T;
    out.prop_torque = np * Q1;

    const double w0 = pr.motor_noload_rpm * 2 * kPi / 60.0;
    const double back = s_.prop_omega / w0;
    double Qm;
    if (pr.esc_mode == EscMode::Governor) {
        const double u = s_.esc_duty;
        Qm = pr.motor_stall_torque * (u - back);
        if (u <= 0.0 && !pr.brake_on_stop) Qm = 0;
    } else {
        const double thr = std::clamp(controls_.throttle, 0.0, 1.0);
        Qm = pr.motor_stall_torque * (thr - back);
        if (thr < back) Qm *= (thr <= 0.0 && !pr.brake_on_stop) ? 0.0 : pr.esc_brake;
    }
    if (steady_motor) Qm = out.prop_torque;
    out.motor_torque = Qm;

    Vec3 Fp = a * T;
    Vec3 v_lat = vap - a * dot(vap, a);
    {
        double vl = norm(v_lat);
        if (vl > 1e-6) {
            double v_in = v_ax + 0.5 * (T > 0 ? std::sqrt(v_ax * v_ax + 2 * T / (rho * A)) - v_ax : 0.0);
            double phi = std::atan2(vl, std::max(v_in, 0.1));
            double vmag = std::hypot(vl, v_in);
            double fn = pr.normal_force_k * rho * A * std::max(n * D, 0.0) * np * vmag * 0.5 * std::sin(2 * phi);
            Fp += -v_lat * (fn / vl);
        }
    }
    F += Fp;
    M += cross(rp, Fp);
    if (!pr.contra) {
        M += a * (-pr.spin * Qm);
        double vtip = std::max(kPi * n * D, 1.0);
        M += cross(cross(v_lat, a), a) * (pr.spin * pr.pfactor_k * std::max(T, 0.0) * R / vtip);
    }

    prop_moment_ = M;

    double v_far = 0;
    if (T > 0) v_far = std::sqrt(v_ax * v_ax + 2 * T / (rho * A)) - v_ax;
    const double R_far = R * std::sqrt((v_ax + 0.5 * v_far) / (v_ax + v_far + 1e-6));

    group_cl_.assign(group_downwash_.size(), 0.0);
    group_area_.assign(group_downwash_.size(), 0.0);
    const double eps = downwash_;
    std::fill(induced_.begin(), induced_.end(), Vec3{});
    std::fill(bend_.begin(), bend_.end(), 0.0);
    for (const auto& k : influence_) {
        induced_[k.on] += k.k * strips_[k.from].gamma;
        bend_[k.on] += k.bend * strips_[k.from].gamma;
    }
    surface_moments_.assign(ac_.surfaces.size(), Vec3{});
    for (size_t si = 0; si < strips_.size(); ++si) {
        Strip& st = strips_[si];
        const Surface& sf = ac_.surfaces[st.surface];
        Vec3 vp = va + cross(w, st.pos) - induced_[si];
        if (gusty) vp -= gust(st.pos);

        if (v_far > 0) {
            Vec3 rel = st.pos - rp;
            double d_aft = -dot(rel, a);
            if (d_aft > 0) {
                Vec3 radial = rel - a * dot(rel, a);
                double rr = norm(radial);
                double grow = std::min(1.0, d_aft / D);
                double rs = R + (R_far - R) * grow;
                double wgt = std::clamp((1.1 * rs - rr) / (0.25 * rs), 0.0, 1.0);
                if (wgt > 0) {
                    vp += a * (v_far * (0.5 + 0.5 * grow) * wgt);
                    if (!pr.contra && rr > 1e-6) {
                        Vec3 tang = cross(a, radial / rr) * pr.spin;
                        vp -= tang * (pr.swirl_factor * v_far * std::min(rr / rs, 1.0) * wgt);
                    }
                }
            }
        }

        double ux = dot(vp, st.ec), un = dot(vp, st.en);
        double V2 = std::sqrt(ux * ux + un * un);
        double alpha = std::atan2(-un, ux);
        if (sf.kind == SurfaceKind::Stab) alpha -= eps;
        const double flow = alpha;
        alpha = wrap_pi(alpha + bend_[si] / std::max(V2, 3.0));

        double delta = 0, tau = 0, cf = 0;
        if (st.control > 0) {
            int ci = channel_index(sf.control.channel);
            delta = sf.control.sign * s_.servo[ci];
            if (ci == 0) delta += s_.servo[3];
            cf = st.hinge;
            tau = flap_effectiveness(cf) * sf.control.effectiveness * st.control;
        }

        double vref = std::max(V2, 3.0);
        double adot = 0;
        if (st.alpha_valid) adot = std::clamp(wrap_pi(alpha - st.alpha_prev) / dt, -40.0, 40.0);
        st.alpha_prev = alpha;
        st.alpha_valid = true;
        double t2 = sf.airfoil.gk_tau2 * st.chord / vref;
        double f0 = static_attachment(sf.airfoil,
                                      alpha - t2 * adot + sf.airfoil.flap_stall_shift * tau * delta);
        double t1 = (f0 < st.f ? sf.airfoil.gk_tau_sep : sf.airfoil.gk_tau_att) * st.chord / vref;
        st.f += (f0 - st.f) * (1.0 - std::exp(-dt / t1));
        st.alpha = alpha;

        if (V2 < 0.2) { st.cl = st.gamma = 0; continue; }
        SectionCoeffs c = section_coeffs(sf.airfoil, alpha, delta, tau, cf, st.f,
                                         sf.aspect_ratio, sf.oswald);
        st.cl = c.cl;
        st.gamma = 0.5 * V2 * st.chord * c.cl;
        double qa = 0.5 * rho * V2 * V2 * st.area;
        double sa = std::sin(flow), ca = std::cos(flow);
        Vec3 lift_dir = st.ec * sa + st.en * ca;
        Vec3 drag_dir = st.ec * (-ca) + st.en * sa;
        Vec3 f = lift_dir * (qa * c.cl) + drag_dir * (qa * c.cd);
        F += f;
        Vec3 ms = cross(st.pos, f) + cross(st.ec, st.en) * (qa * st.chord * c.cm);
        M += ms;
        surface_moments_[st.surface] += ms;

        if (sf.kind == SurfaceKind::Wing || sf.kind == SurfaceKind::Canalizer) {
            group_cl_[sf.group] += c.cl * st.area;
            group_area_[sf.group] += st.area;
        }
    }
    {
        double target = 0;
        for (size_t g = 0; g < group_cl_.size(); ++g)
            if (group_area_[g] > 0) target += group_downwash_[g] * group_cl_[g] / group_area_[g];
        double lag = ac_.tail_arm / std::max(airspeed, 3.0);
        downwash_ += (target - downwash_) * (1.0 - std::exp(-dt / lag));
    }

    const Vec3 M_before_fuse = M;
    const Fuselage& fu = ac_.fuselage;
    double side_area = 0, top_area = 0;
    for (size_t i = 0; i + 1 < fu.stations.size(); ++i) {
        const auto& s0 = fu.stations[i];
        const auto& s1 = fu.stations[i + 1];
        double dx = s0.x - s1.x;
        double xm = 0.5 * (s0.x + s1.x);
        double hw = 0.5 * (s0.width + s1.width);
        double hh = 0.5 * (s0.height + s1.height);
        side_area += hh * dx;
        top_area += hw * dx;
        Vec3 r{xm, 0, fu.z_center + 0.5 * (s0.dz + s1.dz)};
        Vec3 vp = va + cross(w, r);
        if (gusty) vp -= gust(r);
        double vc = std::sqrt(vp.y * vp.y + vp.z * vp.z);
        Vec3 fc{0, -0.5 * rho * vc * vp.y * fu.cd_crossflow * hh * dx,
                -0.5 * rho * vc * vp.z * fu.cd_crossflow_vertical * hw * dx};
        F += fc;
        M += cross(r, fc);
    }
    if (airspeed > 0.5) {
        F += va * (-0.5 * rho * airspeed * fu.cd_axial_area);
        double qd = 0.5 * rho * airspeed * airspeed;
        double beta = std::atan2(va.y, std::hypot(va.x, va.z));
        double alpha = std::atan2(va.z, va.x);
        auto fade = [](double ang) {
            double a = std::fabs(ang);
            return std::clamp(1.0 - (a - deg(20)) / deg(30), 0.0, 1.0);
        };
        Vec3 fy{0, -qd * side_area * fu.side_lift_slope * 0.5 * std::sin(2 * beta) * fade(beta), 0};
        Vec3 fz{0, 0, -qd * top_area * fu.top_lift_slope * 0.5 * std::sin(2 * alpha) * fade(alpha)};
        F += fy + fz;
        M += cross(Vec3{fu.side_cp_x, 0, fu.z_center}, fy) + cross(Vec3{fu.top_cp_x, 0, fu.z_center}, fz);
        M.x += qd * ac_.wing_area * ac_.wing_span * fu.wing_interference_clbeta * 0.5 *
               std::sin(2 * beta) * fade(beta) * fade(alpha);
    }

    fuselage_moment_ = M - M_before_fuse;

    for (const auto& g : ac_.gear) {
        Vec3 pw = s_.pos + q.rotate(g.position);
        if (pw.z <= 0) continue;
        Vec3 vw = s_.vel + q.rotate(cross(w, g.position));
        double N = g.stiffness * pw.z + g.damping * vw.z;
        if (N <= 0) continue;
        out.on_ground = true;
        Vec3 fw{0, 0, -N};
        if (g.wheel) {
            Vec3 fwd = q.rotate(Vec3{1, 0, 0});
            double hdg = std::atan2(fwd.y, fwd.x);
            if (g.steerable) hdg += -0.7 * s_.servo[2];
            Vec3 lon{std::cos(hdg), std::sin(hdg), 0}, lat{-std::sin(hdg), std::cos(hdg), 0};
            double vl = dot(vw, lon), vs = dot(vw, lat);
            fw += lon * (-g.friction_roll * N * std::tanh(vl / 0.2));
            fw += lat * (-g.friction_side * N * std::clamp(vs / 0.3, -1.0, 1.0));
            if (vw.z > 3.5) crashed_ = true;
        } else {
            Vec3 vt{vw.x, vw.y, 0};
            fw += vt * (-g.friction_side * N / std::max(norm(vt), 0.3));
            if (norm(vw) > 4.0) crashed_ = true;
        }
        out.gear_force_world += fw;
        Vec3 fb = q.inv_rotate(fw);
        F += fb;
        M += cross(g.position, fb);
    }

    out.force_body = F;
    out.moment_body = M;
    return out;
}

void Simulator::step(double dt) {
    if (crashed_) { s_.time += dt; return; }

    const double stick[3] = {controls_.aileron, controls_.elevator, controls_.rudder};
    const Channel chans[3] = {Channel::Aileron, Channel::Elevator, Channel::Rudder};
    for (int i = 0; i < 3; ++i) {
        double target = std::clamp(stick[i] + ac_.neutral[i], -1.0, 1.0) * max_deflection_for(ac_, chans[i]);
        s_.servo[i] = move_toward(s_.servo[i], target, ac_.servo.max_rate * dt);
    }
    {
        double max_a = max_deflection_for(ac_, Channel::Aileron);
        double target = std::clamp(controls_.flap, -1.0, 1.0) * max_a;
        const double room = std::max(0.0, max_a - std::fabs(s_.servo[0]));
        target = std::clamp(target, -room, room);
        s_.servo[3] = move_toward(s_.servo[3], target, ac_.servo.max_rate * dt);
    }

    wind_.update(env_, dt);
    update_esc(dt);
    Forces f = compute_forces(dt);
    on_ground_ = f.on_ground;
    last_thrust_ = f.thrust;

    Vec3 accel = s_.att.rotate(f.force_body) / ac_.mass + Vec3{0, 0, kG};
    last_accel_body_ = f.force_body / ac_.mass;

    const Propulsion& pr = ac_.propulsion;
    Vec3 h_prop{};
    if (!pr.contra) h_prop = normalized(pr.axis) * (pr.spin * pr.prop_inertia * s_.prop_omega);
    Vec3 Iw = ac_.inertia * s_.omega;
    Vec3 wdot = inertia_inv_ * (f.moment_body - cross(s_.omega, Iw + h_prop));

    s_.vel += accel * dt;
    s_.omega += wdot * dt;
    s_.pos += s_.vel * dt;
    s_.att.integrate_body_rate(s_.omega, dt);

    double Ip = pr.prop_inertia * pr.num_props();
    s_.prop_omega = std::max(0.0, s_.prop_omega + (f.motor_torque - f.prop_torque) / Ip * dt);

    s_.time += dt;
}

double Simulator::advance(double real_dt, const std::function<void()>& per_step) {
    accumulator_ += real_dt;
    accumulator_ = std::min(accumulator_, max_substeps * fixed_dt);
    while (accumulator_ >= fixed_dt) {
        prev_ = s_;
        step(fixed_dt);
        if (per_step) per_step();
        accumulator_ -= fixed_dt;
    }
    return accumulator_ / fixed_dt;
}

Telemetry Simulator::telemetry() const {
    Telemetry t;
    t.time = s_.time;
    t.pos = s_.pos;
    t.vel = s_.vel;
    t.omega = s_.omega;
    t.accel_body = last_accel_body_;
    s_.att.to_euler(t.roll, t.pitch, t.yaw);
    Vec3 va = s_.att.inv_rotate(s_.vel - wind_at(s_.pos));
    t.airspeed = norm(va);
    t.alpha = std::atan2(va.z, va.x);
    t.beta = t.airspeed > 0.1 ? std::asin(std::clamp(va.y / t.airspeed, -1.0, 1.0)) : 0.0;
    t.load_factor = -last_accel_body_.z / kG;
    t.rpm = s_.prop_omega * 60.0 / (2 * kPi);
    t.thrust = last_thrust_;
    t.rpm_target = ac_.propulsion.esc_mode == EscMode::Governor ? s_.gov_target : 0.0;
    t.wind = wind_at(s_.pos);
    double al = 0, sl = 0, ar = 0, sr = 0, at = 0, stl = 0;
    for (const auto& st : strips_) {
        const Surface& sf = ac_.surfaces[st.surface];
        if (sf.kind == SurfaceKind::Wing) {
            if (st.pos.y < 0) { al += st.area; sl += st.area * (1 - st.f); }
            else { ar += st.area; sr += st.area * (1 - st.f); }
        } else if (sf.kind == SurfaceKind::Stab) {
            at += st.area; stl += st.area * (1 - st.f);
        }
    }
    t.stall_left = al > 0 ? sl / al : 0;
    t.stall_right = ar > 0 ? sr / ar : 0;
    t.stall_tail = at > 0 ? stl / at : 0;
    t.on_ground = on_ground_;
    t.crashed = crashed_;
    t.box = box_status(box_, s_.pos);
    t.controls = controls_;
    t.servo = s_.servo;
    return t;
}
}

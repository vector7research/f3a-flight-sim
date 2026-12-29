// F3A aerobatic box, in the world frame: x out to the box, y right, z down, origin at the pilot's feet
#pragma once

#include <cmath>
#include <vector>

#include "f3a/math.hpp"

namespace f3a {
struct BoxConfig {
    double distance = 150.0;
    double lateral_limit = deg(60);   // rad, each side of the centre line
    double upper_limit = deg(60);     // rad, elevation of the top of the box
    double pilot_eye_height = 1.7;    // m
    double runway_offset = 15.0;
    double runway_length = 100.0;     // m
    double runway_width = 10.0;       // m
};

struct BoxStatus {
    double azimuth = 0;     // rad, + to the right of centre
    double elevation = 0;   // rad, above the pilot's eye
    double range = 0;       // m, horizontal distance from the pilot
    bool inside = false;
    bool out_left = false, out_right = false, out_top = false, behind = false;
};

inline BoxStatus box_status(const BoxConfig& b, const Vec3& p) {
    BoxStatus s;
    double h = -p.z - b.pilot_eye_height;
    s.range = std::sqrt(p.x * p.x + p.y * p.y);
    s.azimuth = std::atan2(p.y, p.x);
    s.elevation = std::atan2(h, s.range);
    s.behind = p.x <= 0;
    s.out_left = s.azimuth < -b.lateral_limit;
    s.out_right = s.azimuth > b.lateral_limit;
    s.out_top = s.elevation > b.upper_limit;
    s.inside = !(s.behind || s.out_left || s.out_right || s.out_top);
    return s;
}

inline std::vector<Vec3> box_frame_segments(const BoxConfig& b, int curve_segments = 24) {
    std::vector<Vec3> seg;
    double d = b.distance;
    double half_w = d * std::tan(b.lateral_limit);
    auto top_z = [&](double y) {
        return -(b.pilot_eye_height + std::tan(b.upper_limit) * std::sqrt(d * d + y * y));
    };
    for (double y : {-half_w, half_w}) {
        seg.push_back({d, y, 0});
        seg.push_back({d, y, top_z(y)});
    }
    for (int i = 0; i < curve_segments; ++i) {
        double y0 = -half_w + 2 * half_w * i / curve_segments;
        double y1 = -half_w + 2 * half_w * (i + 1) / curve_segments;
        seg.push_back({d, y0, top_z(y0)});
        seg.push_back({d, y1, top_z(y1)});
    }
    seg.push_back({d, 0, 0});
    seg.push_back({d, 0, top_z(0)});
    Vec3 eye{0, 0, -b.pilot_eye_height};
    for (double y : {-half_w, half_w}) {
        seg.push_back(eye);
        seg.push_back({d, y, top_z(y)});
        seg.push_back(eye);
        seg.push_back({d, y, -b.pilot_eye_height});
    }
    return seg;
}
}  // namespace f3a

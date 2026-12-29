// Flight data recorder: CSV at 100 Hz in the box frame
#pragma once

#include <cstdio>
#include <string>

#include "f3a/sim.hpp"

namespace f3a {
constexpr int kTelemetryFormatVersion = 1;

class TelemetryRecorder {
public:
    ~TelemetryRecorder() { close(); }

    bool open(const std::string& path, const std::string& aircraft_name);
    void close();
    bool is_open() const { return file_ != nullptr; }

    void sample(const Simulator& sim);
    void write(const Simulator& sim);

    double interval = 0.01;  // 100 Hz

private:
    std::FILE* file_ = nullptr;
    double next_time_ = 0;
};
}  // namespace f3a

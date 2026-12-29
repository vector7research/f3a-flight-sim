// The simulator's airplanes, for the tests and the headless tool
#pragma once

#include <cstdio>
#include <cstdlib>
#include <string>

#include "f3a/aircraft.hpp"

namespace f3a {
inline const char* const kAirplanes[] = {"bj-craft-epilogue", "zn-line-xigris-c2", "hui-yang-proteus-biplane",
                                         "ca-model-voyager"};

inline std::string& chosen_airplane() {
    static std::string key = kAirplanes[0];
    return key;
}

inline Aircraft airplane(const std::string& key = chosen_airplane()) {
    Aircraft ac;
    std::string error;
    if (!load_airplane(F3A_SOURCE_DIR "/godot/airplanes/" + key + ".airplane", ac, &error)) {
        std::fprintf(stderr, "%s\n", error.c_str());
        std::exit(2);
    }
    return ac;
}
}  // namespace f3a

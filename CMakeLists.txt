cmake_minimum_required(VERSION 3.20)
project(f3a_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreaded)  # as godot-cpp: Windows won't link a mix
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(F3A_BUILD_TESTS "Build sim-core tests and headless tools" ON)
option(F3A_BUILD_GDEXTENSION "Build the Godot GDExtension (downloads godot-cpp unless GODOT_CPP_PATH is set)" OFF)

# ---------------------------------------------------------------- sim-core
add_library(f3a_core STATIC
  core/src/aero.cpp
  core/src/aircraft.cpp
  core/src/airplane_file.cpp
  core/src/sim.cpp
  core/src/scenarios.cpp
  core/src/telemetry.cpp
  core/src/trim.cpp
  core/src/wind.cpp
  core/src/autopilot.cpp
)
target_include_directories(f3a_core PUBLIC core/include)
if(MSVC)
  target_compile_options(f3a_core PRIVATE /W4)
else()
  target_compile_options(f3a_core PRIVATE -Wall -Wextra)
endif()

# ---------------------------------------------------------------- tools + tests
if(F3A_BUILD_TESTS)
  add_executable(f3a_headless tools/f3a_headless.cpp)
  target_link_libraries(f3a_headless PRIVATE f3a_core)

  enable_testing()
  add_executable(f3a_tests tests/test_main.cpp)
  target_link_libraries(f3a_tests PRIVATE f3a_core)
  target_compile_definitions(f3a_tests PRIVATE F3A_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  target_compile_definitions(f3a_headless PRIVATE F3A_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME f3a_tests COMMAND f3a_tests)
endif()

# ---------------------------------------------------------------- Godot GDExtension
if(F3A_BUILD_GDEXTENSION)
  add_subdirectory(gdext)
endif()

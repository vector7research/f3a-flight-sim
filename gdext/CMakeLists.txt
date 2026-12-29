# Godot 4 GDExtension wrapping sim-core.
# godot-cpp is fetched automatically, or point GODOT_CPP_PATH at a local checkout.
include(FetchContent)

# Only the Godot classes the extension uses: add to the list when it needs another.
set(GODOTCPP_BUILD_PROFILE "${CMAKE_CURRENT_SOURCE_DIR}/build_profile.json" CACHE PATH "")

set(GODOT_CPP_PATH "" CACHE PATH "Path to a local godot-cpp checkout (branch godot-4.4-stable)")
if(GODOT_CPP_PATH)
  add_subdirectory(${GODOT_CPP_PATH} ${CMAKE_BINARY_DIR}/godot-cpp EXCLUDE_FROM_ALL)
else()
  FetchContent_Declare(godot-cpp
    GIT_REPOSITORY https://github.com/godotengine/godot-cpp.git
    GIT_TAG godot-4.4-stable
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(godot-cpp)
endif()

# One optimised build per platform is referenced by godot/bin/f3a_sim.gdextension.
set(F3A_GODOT_TARGET template_release)
set(LINK_TARGET godot-cpp::${F3A_GODOT_TARGET})

add_library(f3a_gdext SHARED
  src/f3a_sim_node.cpp
  src/register_types.cpp
)
target_link_libraries(f3a_gdext PRIVATE f3a_core ${LINK_TARGET})

get_target_property(GODOTCPP_SUFFIX ${LINK_TARGET} GODOTCPP_SUFFIX)
set(F3A_BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../godot/bin")
set_target_properties(f3a_gdext PROPERTIES
  OUTPUT_NAME "f3a_sim${GODOTCPP_SUFFIX}"
  PREFIX "lib"
  CXX_VISIBILITY_PRESET hidden
  LIBRARY_OUTPUT_DIRECTORY "$<1:${F3A_BIN_DIR}>"
  RUNTIME_OUTPUT_DIRECTORY "$<1:${F3A_BIN_DIR}>"
)
if(APPLE)
  set_target_properties(f3a_gdext PROPERTIES SUFFIX ".dylib")
endif()

cmake_minimum_required(VERSION 3.16)
project(duk_collision_observer LANGUAGES CXX)

# Load the Jazzy vendor package prefixes when present. Versioned imported
# targets also allow standalone Harmonic installations.
find_package(gz_sim_vendor QUIET)
find_package(gz_plugin_vendor QUIET)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(duk_collision_observer SHARED CollisionObserver.cc)
target_compile_features(duk_collision_observer PRIVATE cxx_std_17)
target_compile_definitions(duk_collision_observer PRIVATE DUK_GZ_VERSION="${gz-sim8_VERSION}")
target_link_libraries(duk_collision_observer PRIVATE gz-sim8::gz-sim8 gz-plugin2::gz-plugin2)

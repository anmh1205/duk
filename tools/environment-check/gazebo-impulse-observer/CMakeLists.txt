cmake_minimum_required(VERSION 3.16)
project(duk_impulse_observer LANGUAGES CXX)

# ROS Jazzy vendor prefixes when present; also usable with standalone Harmonic.
find_package(gz_sim_vendor QUIET)
find_package(gz_plugin_vendor QUIET)
find_package(gz_msgs_vendor QUIET)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-msgs10 REQUIRED)

add_library(duk_impulse_observer SHARED ImpulseObserver.cc)
target_compile_features(duk_impulse_observer PRIVATE cxx_std_17)
target_link_libraries(duk_impulse_observer PRIVATE gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2 gz-msgs10::gz-msgs10)

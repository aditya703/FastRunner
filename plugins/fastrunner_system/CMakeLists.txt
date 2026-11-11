cmake_minimum_required(VERSION 3.22.1 FATAL_ERROR)

# Jetty (gz-sim 10) uses unversioned package/target names: gz-cmake, gz-sim, gz-plugin.
# Pattern taken from gz-sim's gz-sim10 branch, examples/plugin/hello_world.
find_package(gz-cmake REQUIRED)

project(FastRunnerSystem LANGUAGES CXX)

gz_find_package(gz-plugin REQUIRED COMPONENTS register)
gz_find_package(gz-sim REQUIRED)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)  # physics-rate code: optimise, keep symbols for lldb
endif()

add_library(FastRunnerSystem SHARED FastRunnerSystem.cc)
target_compile_features(FastRunnerSystem PRIVATE cxx_std_17)
target_link_libraries(FastRunnerSystem
  PRIVATE gz-plugin::gz-plugin
  PRIVATE gz-sim::gz-sim)

# scripts/sim.sh puts <build>/lib on GZ_SIM_SYSTEM_PLUGIN_PATH.
set_target_properties(FastRunnerSystem PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

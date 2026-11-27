cmake_minimum_required(VERSION 3.22.1 FATAL_ERROR)

# Jetty (gz-sim 10) uses unversioned package/target names: gz-cmake, gz-sim, gz-plugin.
find_package(gz-cmake REQUIRED)

project(FastRunnerSprings LANGUAGES CXX)

gz_find_package(gz-plugin REQUIRED COMPONENTS register)
gz_find_package(gz-sim REQUIRED)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

add_library(FastRunnerSprings SHARED FastRunnerSprings.cc)
target_compile_features(FastRunnerSprings PRIVATE cxx_std_17)
target_link_libraries(FastRunnerSprings
  PRIVATE gz-plugin::gz-plugin
  PRIVATE gz-sim::gz-sim)

# Put <build>/lib on GZ_SIM_SYSTEM_PLUGIN_PATH so gz sim can find the plugin.
set_target_properties(FastRunnerSprings PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

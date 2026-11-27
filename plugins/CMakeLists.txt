cmake_minimum_required(VERSION 3.22.1 FATAL_ERROR)

# Builds every FastRunner gz-sim plugin into <build>/lib:
#   cmake -S plugins -B build && cmake --build build
# Run gz sim with GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build/lib.
project(FastRunnerPlugins LANGUAGES CXX)

add_subdirectory(achilles_coupling)
add_subdirectory(fastrunner_springs)

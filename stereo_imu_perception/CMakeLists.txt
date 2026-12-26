cmake_minimum_required(VERSION 3.10)
project(stereo_imu_perception LANGUAGES CXX)

# Keep core capture and sync code C++11-compatible so it builds cleanly on both
# host GCC 11.4 (WSL2 Ubuntu 22.04) and i.MX6ULL Linaro GCC 4.9.4.
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_CAPTURE "Build V4L2 capture tools" ON)
option(BUILD_SYNC "Build software frame pairing tools" ON)
option(BUILD_PERCEPTION "Build bounded inference pipeline tools" ON)
option(BUILD_TESTS "Build unit tests" ON)

if(BUILD_TESTS)
    enable_testing()
endif()

if(BUILD_CAPTURE)
    add_subdirectory(capture)
endif()

if(BUILD_SYNC)
    add_subdirectory(sync)
endif()

if(BUILD_PERCEPTION)
    add_subdirectory(perception)
endif()

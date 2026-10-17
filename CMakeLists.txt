cmake_minimum_required(VERSION 3.21)
project(misstep_cpp_smoke_test LANGUAGES C CXX)

include(FetchContent)

set(BUILD_EXAMPLES OFF CACHE BOOL "Do not build raylib examples" FORCE)
set(BUILD_GAMES OFF CACHE BOOL "Do not build raylib games" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "Do not build raylib tests" FORCE)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(raylib)

add_executable(misstep_smoke src/main.cpp src/maze.cpp src/route_tracker.cpp
    src/misstep_detector.cpp src/misstep_detector_tests.cpp
    src/shift_system.cpp src/shift_system_tests.cpp)
target_compile_features(misstep_smoke PRIVATE cxx_std_20)
target_link_libraries(misstep_smoke PRIVATE raylib)

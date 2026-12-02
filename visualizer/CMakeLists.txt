cmake_minimum_required(VERSION 3.14)

include(FetchContent)

# raylib: small C library for windowing, 3D drawing and input.
# raylib 5.5 needs GLFW >= 3.4 (Ubuntu 24.04 ships 3.3), so it builds its bundled copy (X11).
set(USE_EXTERNAL_GLFW OFF CACHE STRING "" FORCE)
set(BUILD_EXAMPLES    OFF CACHE BOOL   "" FORCE)
FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG 5.5
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(raylib)

add_library(visualizer src/visualizer.cpp)
target_include_directories(visualizer PUBLIC include)
target_link_libraries(visualizer PUBLIC model utilities PRIVATE raylib)

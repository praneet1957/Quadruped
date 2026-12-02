cmake_minimum_required(VERSION 3.11)
project(quadruped)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

add_subdirectory(utilities)
add_subdirectory(rigid_body_dynamics)
add_subdirectory(visualizer)
add_subdirectory(examples)

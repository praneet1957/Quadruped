cmake_minimum_required(VERSION 3.11)
project(examples)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF) 

add_executable(planar_leg robots/planar_leg.cpp)
target_include_directories(planar_leg PRIVATE include robots)
target_link_libraries(planar_leg PRIVATE rbdl model utilities visualizer)

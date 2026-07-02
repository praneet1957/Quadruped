cmake_minimum_required(VERSION 3.10)
project(rbdl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(model INTERFACE)
target_link_libraries(model INTERFACE utilities)
target_include_directories(model INTERFACE include src)

add_library(rbdl INTERFACE)
target_include_directories(rbdl INTERFACE include src)
target_link_libraries(rbdl INTERFACE model utilities)


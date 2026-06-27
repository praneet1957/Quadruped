cmake_minimum_required(VERSION 3.10)
project(rbdl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(model src/model.cpp)
target_link_libraries(model PUBLIC utilities)
target_include_directories(model PRIVATE include)

add_executable(${PROJECT_NAME} src/dynamics.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE include model )
target_link_libraries(${PROJECT_NAME} PUBLIC utilities)


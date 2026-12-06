cmake_minimum_required(VERSION 3.24)
project(raptor_geom_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(raptor_geom_cpp STATIC
    mesh_ops.cpp
    mesh_ops.hpp
)
target_include_directories(raptor_geom_cpp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

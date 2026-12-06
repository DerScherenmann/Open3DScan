cmake_minimum_required(VERSION 3.24)
project(raptor_geom_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Offline geometry/meshing/CAD static library targets will be added in Phases 4-5
# (PoissonRecon, CGAL/libigl, xatlas/mvs-texturing, OpenCASCADE).

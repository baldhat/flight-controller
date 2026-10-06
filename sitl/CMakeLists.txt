cmake_minimum_required(VERSION 3.16)

project(controller_python LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Use modern CMake Python detection
set(PYBIND11_FINDPYTHON ON)

# Force CMake to use Isaac Sim's Python
set(Python_EXECUTABLE "/home/baldhat/isaacsim/kit/python/bin/python3")

message(STATUS "Python executable: ${Python_EXECUTABLE}")
message(STATUS "Python version: ${Python_VERSION}")
message(STATUS "Python include dirs: ${Python_INCLUDE_DIRS}")

find_package(Python COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(
        sitl_controller
        bindings.cpp
        ../src/Controller.cpp
        ../src/Input.cpp
)

target_include_directories(
        sitl_controller
        PRIVATE
        ../include
)
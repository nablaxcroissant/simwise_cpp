cmake_minimum_required(VERSION 3.16)

project(simwise_cpp)

set(CMAKE_CXX_STANDARD 17)

# Create demo app executable
add_executable(simwise_cpp
    apps/main.cpp)

# Include directory
target_include_directories(simwise_cpp PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# Import Eigen (Linear algebra library)
find_package(Eigen3 3.3 REQUIRED)

# ///// Math /////
# Add math library
add_library(math
    src/math/linalg.cpp
    src/math/quaternion.cpp)
# Add includes to math library
target_include_directories(math
    PUBLIC include)

target_link_libraries(math
    PUBLIC 
    Eigen3::Eigen)

# ///// Dynamics /////
add_library(dynamics
    src/dynamics/dynamics.cpp)

target_include_directories(dynamics
    PUBLIC include)

target_link_libraries(dynamics
    PUBLIC
    math)

# //// Satellite /////
add_library(satellite
    src/satellite/satellite.cpp
    src/satellite/state.cpp)

target_include_directories(satellite PUBLIC include)

target_link_libraries(satellite
    PUBLIC
    math dynamics)

# ///// Demo /////
# Link math library to demo executable
target_link_libraries(simwise_cpp
    math
    dynamics
    satellite)


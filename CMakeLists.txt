cmake_minimum_required(VERSION 3.20)

project(uav_gnc_mpc
  VERSION 0.1.0
  DESCRIPTION "Autonomous UAV Guidance, Navigation and Control using MPC"
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(UAV_GNC_BUILD_TESTS "Build GoogleTest unit tests" ON)

include(FetchContent)
include(cmake/CompilerWarnings.cmake)

# --- Eigen3 (system package first, FetchContent fallback) ---
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(NOT Eigen3_FOUND)
  message(STATUS "Eigen3 not found locally; fetching Eigen 3.4.0 via FetchContent")
  set(_prev_build_testing ${BUILD_TESTING})
  set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
  set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
  set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(
    eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  FetchContent_MakeAvailable(eigen)
  set(BUILD_TESTING ${_prev_build_testing} CACHE BOOL "" FORCE)
endif()

# --- Core module: uav_common ---
add_library(uav_common
  src/common/types.cpp
  src/common/quaternion.cpp
)
add_library(uav_gnc::common ALIAS uav_common)

target_include_directories(uav_common
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(uav_common
  PUBLIC
    Eigen3::Eigen
  PRIVATE
    uav_project_warnings
)

# --- Dynamics module: uav_dynamics ---
add_library(uav_dynamics
  src/dynamics/motor_model.cpp
  src/dynamics/quadrotor_model.cpp
)
add_library(uav_gnc::dynamics ALIAS uav_dynamics)

target_link_libraries(uav_dynamics
  PUBLIC
    uav_gnc::common
  PRIVATE
    uav_project_warnings
)

# --- Simulation module: uav_simulation ---
add_library(uav_simulation
  src/simulation/simulator.cpp
)
add_library(uav_gnc::simulation ALIAS uav_simulation)

target_link_libraries(uav_simulation
  PUBLIC
    uav_gnc::dynamics
  PRIVATE
    uav_project_warnings
)

# --- Applications ---
add_executable(run_open_loop_sim
  apps/run_open_loop_sim.cpp
)

target_link_libraries(run_open_loop_sim
  PRIVATE
    uav_gnc::simulation
    uav_project_warnings
)

# --- Unit tests ---
if(UAV_GNC_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

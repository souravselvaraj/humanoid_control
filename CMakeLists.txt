# humanoid_control: ROS-free centroidal MPC + whole-body control for the Unitree G1 (23-DoF).
# Build-time dependencies come from the uv environment (.venv, see pyproject.toml / uv.lock)
# and from pinned FetchContent sources (cmake/Dependencies.cmake). No Python at runtime.
cmake_minimum_required(VERSION 3.28)
project(humanoid_control VERSION 0.0.1 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)            # C++17: Jetson toolchain (nvcc 11.4 / gcc 9) compatibility
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(HC_BUILD_TESTS "Build unit and smoke tests" ON)
option(HC_BUILD_BENCHMARKS "Build microbenchmarks" ON)
option(HC_WITH_MUJOCO "Build MuJoCo-dependent components (simulation only)" ON)
option(HC_WITH_CUDA "Build optional CUDA components" OFF)
option(HC_WITH_SDK2 "Build the Unitree SDK2 hardware interface (M12; needs unitree_sdk2 in /usr/local)" OFF)
# D-074: the only build whose programs can command the robot (g1_stage2a_damping and g1_dds_control with --hardware, behind a
# launch gate and the operator's confirmation). Off everywhere but the `robot` preset; every other build stays loopback only.
option(HC_ROBOT_NETWORK "Build the robot-network launch gate (needs HC_WITH_SDK2): stage 2a and the controller may command the robot" OFF)
if(HC_ROBOT_NETWORK AND NOT HC_WITH_SDK2)
  message(FATAL_ERROR "HC_ROBOT_NETWORK needs HC_WITH_SDK2")
endif()
if(HC_ROBOT_NETWORK)
  message(STATUS "HC_ROBOT_NETWORK=ON: this build's g1_stage2a_damping, g1_posture and g1_dds_control can command the robot (D-074, D-075)")
endif()

# NOTE: no -march=native. libpinocchio is a prebuilt wheel compiled for the baseline ISA; Eigen
# fixed-size members in pinocchio::Model/Data change alignment with vectorization flags, so mixing
# flags across the library boundary would be an ODR/ABI violation. See docs/DECISIONS.md (D-007).

include(cmake/Dependencies.cmake)

# pinocchio::pinocchio propagates OpenMP::OpenMP_CXX (-fopenmp) to consumers. With _OPENMP defined,
# Eigen silently parallelizes large dynamic-size products with OpenMP threads, which is unacceptable
# for real-time threads (hidden thread pools, scheduler-dependent latency) and made a pinned M0
# benchmark ~1000x slower. The prebuilt Pinocchio/coal libraries import no OpenMP symbols, so
# disabling Eigen's parallelization in our translation units is sufficient. See D-008.
add_compile_definitions(EIGEN_DONT_PARALLELIZE)

# Warning set applied to our own targets only (never to third-party code).
add_library(humanoid_warnings INTERFACE)
target_compile_options(humanoid_warnings INTERFACE
  $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wconversion -Wno-sign-conversion>)

# Robot description files (URDF, MJCF, provenance) of the G1 example.
set(HC_G1_DESCRIPTION_DIR "${CMAKE_CURRENT_SOURCE_DIR}/humanoid_examples/humanoid_g1/description")
set(HC_G1_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/humanoid_examples/humanoid_g1/config")

if(HC_WITH_CUDA)
  include(cmake/Cuda.cmake)
endif()

# Modules (one library each; see docs/ARCHITECTURE.md). Order follows the dependency graph.
add_subdirectory(humanoid_common)
add_subdirectory(humanoid_optimization)
add_subdirectory(humanoid_model)
add_subdirectory(humanoid_contact)
add_subdirectory(humanoid_interface)
add_subdirectory(humanoid_planning)
add_subdirectory(humanoid_mpc)
add_subdirectory(humanoid_estimation)
add_subdirectory(humanoid_safety)
add_subdirectory(humanoid_wbc)
add_subdirectory(humanoid_controllers)
add_subdirectory(humanoid_hw)  # M12; DDS parts only with HC_WITH_SDK2
if(HC_WITH_MUJOCO)
  add_subdirectory(humanoid_mujoco)
  add_subdirectory(apps)
endif()

if(HC_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(HC_BUILD_BENCHMARKS)
  add_subdirectory(bench)
endif()

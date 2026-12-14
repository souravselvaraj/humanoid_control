# M0 microbenchmarks (preliminary; results and caveats in docs/BENCHMARKS.md).
add_executable(bench_m0_cpu bench_m0_cpu.cpp)
target_link_libraries(bench_m0_cpu PRIVATE pinocchio::pinocchio blasfeo Eigen3::Eigen humanoid_warnings)
target_compile_definitions(bench_m0_cpu PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")

if(HC_WITH_CUDA)
  add_executable(bench_m0_gpu bench_m0_gpu.cu)
  # Static CUDA runtime: no runtime dependency on the toolkit location (only the driver is needed).
  target_link_libraries(bench_m0_gpu PRIVATE CUDA::cudart_static)
endif()

# M1 benchmarks (structured QPs; SQP closed loop). Reuse the test problem generators.
if(HC_BUILD_TESTS)
  add_executable(bench_m1_ocp_qp bench_m1_ocp_qp.cpp)
  target_link_libraries(bench_m1_ocp_qp PRIVATE humanoid_optimization humanoid_test_support humanoid_warnings)
  # Performance investigation; interposes malloc to count allocations (not for sanitizer builds).
  add_executable(bench_m1_profile bench_m1_profile.cpp ${CMAKE_SOURCE_DIR}/tests/support/malloc_counter.cpp)
  target_link_libraries(bench_m1_profile PRIVATE humanoid_optimization humanoid_test_support hpipm blasfeo humanoid_warnings)
  add_executable(bench_m1_pendulum_cases bench_m1_pendulum_cases.cpp)
  target_link_libraries(bench_m1_pendulum_cases PRIVATE humanoid_optimization humanoid_test_support humanoid_warnings)
  add_executable(bench_m1_mpc_pendulum bench_m1_mpc_pendulum.cpp)
  target_link_libraries(bench_m1_mpc_pendulum PRIVATE humanoid_optimization humanoid_test_support humanoid_warnings)
endif()
if(HC_BUILD_TESTS)
  add_executable(bench_m1_scaling bench_m1_scaling.cpp)
  target_link_libraries(bench_m1_scaling PRIVATE humanoid_optimization humanoid_test_support proxsuite::proxsuite humanoid_warnings)
endif()
if(HC_BUILD_TESTS)
  add_executable(bench_m1_options bench_m1_options.cpp)
  target_link_libraries(bench_m1_options PRIVATE humanoid_optimization_nlp_ipm humanoid_test_support proxsuite::proxsuite humanoid_warnings)
endif()
if(HC_BUILD_TESTS)
  # G1 standing comparison (O1/O2/O3); interposes malloc to count allocations per tick.
  add_executable(bench_g1_standing bench_g1_standing.cpp ${CMAKE_SOURCE_DIR}/tests/support/malloc_counter.cpp)
  target_link_libraries(bench_g1_standing PRIVATE humanoid_interface humanoid_mpc humanoid_optimization_nlp_ipm humanoid_test_support proxsuite::proxsuite humanoid_warnings)
  target_compile_definitions(bench_g1_standing PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")
endif()
# D-053: isolated stage-parallel evaluation of the G1 kinematic-centroidal OCP (1..4 pool participants).
find_package(Threads REQUIRED)
add_executable(bench_stage_parallel bench_stage_parallel.cpp)
target_link_libraries(bench_stage_parallel PRIVATE humanoid_interface humanoid_optimization humanoid_common Threads::Threads humanoid_warnings)
target_compile_definitions(bench_stage_parallel PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")

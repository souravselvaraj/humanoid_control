# M0 microbenchmarks (preliminary; results and caveats in docs/BENCHMARKS.md).
add_executable(bench_m0_cpu bench_m0_cpu.cpp)
target_link_libraries(bench_m0_cpu PRIVATE pinocchio::pinocchio blasfeo Eigen3::Eigen hc_warnings)
target_compile_definitions(bench_m0_cpu PRIVATE HC_ROBOTS_DIR="${HC_ROBOTS_DIR}")

if(HC_WITH_CUDA)
  add_executable(bench_m0_gpu bench_m0_gpu.cu)
  # Static CUDA runtime: no runtime dependency on the toolkit location (only the driver is needed).
  target_link_libraries(bench_m0_gpu PRIVATE CUDA::cudart_static)
endif()

# M1 benchmarks (structured QPs; SQP closed loop). Reuse the test problem generators.
if(HC_BUILD_TESTS)
  add_executable(bench_m1_ocp_qp bench_m1_ocp_qp.cpp)
  target_link_libraries(bench_m1_ocp_qp PRIVATE hc_qp_hpipm hc_test_support hc_warnings)
  # Performance investigation; interposes malloc to count allocations (not for sanitizer builds).
  add_executable(bench_m1_profile bench_m1_profile.cpp ${CMAKE_SOURCE_DIR}/tests/support/malloc_counter.cpp)
  target_link_libraries(bench_m1_profile PRIVATE hc_sqp hc_test_support hpipm blasfeo hc_warnings)
  add_executable(bench_m1_pendulum_cases bench_m1_pendulum_cases.cpp)
  target_link_libraries(bench_m1_pendulum_cases PRIVATE hc_sqp hc_test_support hc_warnings)
  add_executable(bench_m1_mpc_pendulum bench_m1_mpc_pendulum.cpp)
  target_link_libraries(bench_m1_mpc_pendulum PRIVATE hc_sqp hc_test_support hc_warnings)
endif()
if(HC_BUILD_TESTS)
  add_executable(bench_m1_scaling bench_m1_scaling.cpp)
  target_link_libraries(bench_m1_scaling PRIVATE hc_qp_hpipm hc_test_support proxsuite::proxsuite hc_warnings)
endif()
if(HC_BUILD_TESTS)
  add_executable(bench_m1_options bench_m1_options.cpp)
  target_link_libraries(bench_m1_options PRIVATE hc_nlp_ipm hc_test_support proxsuite::proxsuite hc_warnings)
endif()
if(HC_BUILD_TESTS)
  # G1 standing comparison (O1/O2/O3); interposes malloc to count allocations per tick.
  add_executable(bench_g1_standing bench_g1_standing.cpp ${CMAKE_SOURCE_DIR}/tests/support/malloc_counter.cpp)
  target_link_libraries(bench_g1_standing PRIVATE hc_mpc hc_nlp_ipm hc_test_support proxsuite::proxsuite hc_warnings)
  target_compile_definitions(bench_g1_standing PRIVATE HC_ROBOTS_DIR="${HC_ROBOTS_DIR}")
endif()

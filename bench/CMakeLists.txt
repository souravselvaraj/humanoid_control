# M0 microbenchmarks (preliminary; results and caveats in docs/BENCHMARKS.md).
add_executable(bench_m0_cpu bench_m0_cpu.cpp)
target_link_libraries(bench_m0_cpu PRIVATE pinocchio::pinocchio blasfeo Eigen3::Eigen hc_warnings)
target_compile_definitions(bench_m0_cpu PRIVATE HC_ROBOTS_DIR="${HC_ROBOTS_DIR}")

if(HC_WITH_CUDA)
  add_executable(bench_m0_gpu bench_m0_gpu.cu)
  # Static CUDA runtime: no runtime dependency on the toolkit location (only the driver is needed).
  target_link_libraries(bench_m0_gpu PRIVATE CUDA::cudart_static)
endif()

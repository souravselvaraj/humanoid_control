# Optional CUDA support (HC_WITH_CUDA). The CPU implementation is always the numerical reference.
# - Laptop: CUDA 12.9.1 from scripts/fetch_cuda_redist.sh (sm_120 needs >= 12.8).
# - Jetson Orin: JetPack-provided toolkit (sm_87); CUDA code is kept C++17 for nvcc 11.4 compatibility.
# No fast-math flags by default (PLAN.md section 7): they are introduced only after measuring their
# numerical effect.
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    set(CMAKE_CUDA_ARCHITECTURES 120)
  else()
    set(CMAKE_CUDA_ARCHITECTURES 87)
  endif()
endif()
enable_language(CUDA)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_EXTENSIONS OFF)
find_package(CUDAToolkit REQUIRED)
if(CMAKE_CUDA_COMPILER_VERSION VERSION_LESS 11.4)
  message(FATAL_ERROR "CUDA >= 11.4 required, found ${CMAKE_CUDA_COMPILER_VERSION}")
endif()
message(STATUS "CUDA ${CMAKE_CUDA_COMPILER_VERSION}, architectures: ${CMAKE_CUDA_ARCHITECTURES}")

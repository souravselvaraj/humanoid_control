# Pinned third-party dependencies.
#   - From the uv environment (uv.lock): Eigen 3.4.1, Pinocchio 4.1.0, ProxSuite 0.8.4 (cmeel wheels).
#   - From FetchContent at fixed commits / hashes: BLASFEO, HPIPM, MuJoCo (prebuilt), GoogleTest.
include(FetchContent)

# ---------------------------------------------------------------------------------------------
# uv environment (cmeel prefix). Python is used only here, at configure time.
# ---------------------------------------------------------------------------------------------
if(NOT HC_CMEEL_PREFIX)
  set(_hc_venv_python "${CMAKE_SOURCE_DIR}/.venv/bin/python")
  if(NOT EXISTS "${_hc_venv_python}")
    message(FATAL_ERROR "uv environment not found. Run `uv sync --locked` in ${CMAKE_SOURCE_DIR} first.")
  endif()
  execute_process(COMMAND "${_hc_venv_python}" -m cmeel cmake
                  OUTPUT_VARIABLE HC_CMEEL_PREFIX OUTPUT_STRIP_TRAILING_WHITESPACE
                  COMMAND_ERROR_IS_FATAL ANY)
  set(HC_CMEEL_PREFIX "${HC_CMEEL_PREFIX}" CACHE PATH "cmeel prefix of the uv environment")
endif()
list(PREPEND CMAKE_PREFIX_PATH "${HC_CMEEL_PREFIX}")
message(STATUS "cmeel prefix: ${HC_CMEEL_PREFIX}")

# Exact versions: a mismatch means the lock file and the environment disagree.
find_package(Eigen3 3.4.1 EXACT REQUIRED CONFIG)
find_package(pinocchio 4.1.0 EXACT REQUIRED CONFIG)
# Only the scalar component: the "vectorized" ones need simde, which we do not use.
find_package(proxsuite 0.8.4 EXACT REQUIRED CONFIG COMPONENTS proxsuite)
message(STATUS "Eigen3 ${Eigen3_VERSION}: ${Eigen3_DIR}")
message(STATUS "pinocchio ${pinocchio_VERSION}: ${pinocchio_DIR}")
message(STATUS "proxsuite ${proxsuite_VERSION}: ${proxsuite_DIR}")

# ---------------------------------------------------------------------------------------------
# BLASFEO 0.1.4.3 + HPIPM 0.1.4 (BSD-2). Both projects use a cache variable named TARGET with
# different meanings, so it is forced to the right value immediately before each subproject.
# ---------------------------------------------------------------------------------------------
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  set(HC_BLASFEO_TARGET "X64_INTEL_HASWELL" CACHE STRING "BLASFEO kernel target (AVX2+FMA)")
  set(HC_HPIPM_TARGET "AVX" CACHE STRING "HPIPM target")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(HC_BLASFEO_TARGET "ARMV8A_ARM_CORTEX_A76" CACHE STRING "BLASFEO kernel target (closest to Cortex-A78AE)")
  set(HC_HPIPM_TARGET "GENERIC" CACHE STRING "HPIPM target")
else()
  message(FATAL_ERROR "Unsupported processor: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

FetchContent_Declare(blasfeo
  GIT_REPOSITORY https://github.com/giaf/blasfeo.git
  GIT_TAG        5cb0a065895479e7dc54c1771fec48548aec0746  # tag 0.1.4.3
  EXCLUDE_FROM_ALL SYSTEM)
set(TARGET "${HC_BLASFEO_TARGET}" CACHE STRING "" FORCE)
set(LA "HIGH_PERFORMANCE" CACHE STRING "" FORCE)
set(MF "PANELMAJ" CACHE STRING "" FORCE)
set(BLAS_API OFF CACHE BOOL "" FORCE)         # do not export standard BLAS symbols (avoid clashes)
set(BLASFEO_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BLASFEO_TESTING OFF CACHE BOOL "" FORCE)
set(BLASFEO_BENCHMARKS OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(blasfeo)

FetchContent_Declare(hpipm
  GIT_REPOSITORY https://github.com/giaf/hpipm.git
  GIT_TAG        d4b267ba322aed8343a446d552cf048a2f8cf624  # tag 0.1.4
  EXCLUDE_FROM_ALL SYSTEM)
set(TARGET "${HC_HPIPM_TARGET}" CACHE STRING "" FORCE)
set(HPIPM_TESTING OFF CACHE BOOL "" FORCE)
set(HPIPM_FIND_BLASFEO OFF CACHE BOOL "" FORCE)
set(BLASFEO_INCLUDE_DIR "${blasfeo_SOURCE_DIR}/include" CACHE STRING "" FORCE)
FetchContent_MakeAvailable(hpipm)
target_include_directories(blasfeo SYSTEM INTERFACE
  $<BUILD_INTERFACE:${blasfeo_SOURCE_DIR}/include> $<BUILD_INTERFACE:${blasfeo_BINARY_DIR}/include>)
message(STATUS "BLASFEO target: ${HC_BLASFEO_TARGET}, HPIPM target: ${HC_HPIPM_TARGET}")

# ---------------------------------------------------------------------------------------------
# MuJoCo 3.17.0 official prebuilt release (simulation only; never linked by control libraries).
# ---------------------------------------------------------------------------------------------
if(HC_WITH_MUJOCO)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
    set(_hc_mj_arch x86_64)
    set(_hc_mj_sha256 b3246fc698ca27e05ce36047fe2b6866fe23c9e95a26b3a84dd48f011b85e3e4)
  else()
    set(_hc_mj_arch aarch64)
    set(_hc_mj_sha256 55467a37b74e7d943899768aee820e6754a66811ae5ffa17d2768f0c40fc983a)
  endif()
  FetchContent_Declare(mujoco
    URL      https://github.com/google-deepmind/mujoco/releases/download/3.17.0/mujoco-3.17.0-linux-${_hc_mj_arch}.tar.gz
    URL_HASH SHA256=${_hc_mj_sha256})
  FetchContent_MakeAvailable(mujoco)   # tarball has no CMakeLists.txt: populate only
  add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${mujoco_SOURCE_DIR}/lib/libmujoco.so.3.17.0"
    IMPORTED_SONAME "libmujoco.so.3.17.0"
    INTERFACE_INCLUDE_DIRECTORIES "${mujoco_SOURCE_DIR}/include")
  message(STATUS "MuJoCo 3.17.0: ${mujoco_SOURCE_DIR}")

  # G1 meshes from the same pinned unitree_rl_gym commit as humanoid_examples/humanoid_g1/description (BSD-3). Not committed
  # (~52 MB). Twenty of the MJCF mesh geoms are collision geoms (self-collision, knee/hand contact),
  # so simulation must load them; stripping meshes would silently change the plant.
  FetchContent_Declare(unitree_rl_gym
    URL      https://github.com/unitreerobotics/unitree_rl_gym/archive/276801e46c5d433564f24658bac64f254b7d2d4b.tar.gz
    URL_HASH SHA256=545ead52777901578fb645be4eba9dbe51b46dedb67f12545f6fa98f4cbf8d1e)
  FetchContent_MakeAvailable(unitree_rl_gym)  # archive has no top-level CMakeLists.txt: populate only
  set(HC_G1_MESH_DIR "${unitree_rl_gym_SOURCE_DIR}/resources/robots/g1_description/meshes"
      CACHE INTERNAL "G1 mesh directory (pinned unitree_rl_gym)")
endif()

# ---------------------------------------------------------------------------------------------
# GoogleTest 1.17.0 (tests only)
# ---------------------------------------------------------------------------------------------
if(HC_BUILD_TESTS)
  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        52eb8108c5bdec04579160ae17225d66034bd723  # tag v1.17.0
    EXCLUDE_FROM_ALL SYSTEM)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  include(GoogleTest)
endif()

# Test helper: one GoogleTest executable per file, discovered by CTest.
function(hc_add_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE GTest::gtest_main hc_warnings)
  target_compile_definitions(${name} PRIVATE HC_ROBOTS_DIR="${HC_ROBOTS_DIR}")
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
endfunction()

# M0 smoke tests: verify that each pinned dependency builds, links and computes correctly.
hc_add_test(test_smoke_pinocchio smoke/test_smoke_pinocchio.cpp)
target_link_libraries(test_smoke_pinocchio PRIVATE pinocchio::pinocchio)

hc_add_test(test_smoke_qp smoke/test_smoke_qp.cpp)
target_link_libraries(test_smoke_qp PRIVATE hpipm proxsuite::proxsuite Eigen3::Eigen)

if(HC_WITH_MUJOCO)
  hc_add_test(test_smoke_mujoco smoke/test_smoke_mujoco.cpp)
  target_link_libraries(test_smoke_mujoco PRIVATE mujoco::mujoco)
  target_compile_definitions(test_smoke_mujoco PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
endif()

# M1: optimal-control layer.
add_library(hc_test_support STATIC support/dense_qp.cpp support/random_ocp_qp.cpp support/qp_transforms.cpp)
target_include_directories(hc_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_test_support PUBLIC hc_ocp Eigen3::Eigen PRIVATE hc_warnings)

hc_add_test(test_ocp_qp_hpipm ocp/test_ocp_qp_hpipm.cpp)
target_link_libraries(test_ocp_qp_hpipm PRIVATE hc_qp_hpipm hc_test_support proxsuite::proxsuite)

hc_add_test(test_qp_failure_paths ocp/test_qp_failure_paths.cpp)
target_link_libraries(test_qp_failure_paths PRIVATE hc_qp_hpipm hc_test_support)

# Interposes malloc: only in this executable (incompatible with sanitizer builds).
hc_add_test(test_qp_allocation ocp/test_qp_allocation.cpp support/malloc_counter.cpp)
target_link_libraries(test_qp_allocation PRIVATE hc_qp_hpipm hc_test_support)

hc_add_test(test_problem_derivatives ocp/test_problem_derivatives.cpp)
target_link_libraries(test_problem_derivatives PRIVATE hc_sqp hc_test_support)

hc_add_test(test_sqp ocp/test_sqp.cpp)
target_link_libraries(test_sqp PRIVATE hc_sqp hc_test_support)

hc_add_test(test_sqp_allocation ocp/test_sqp_allocation.cpp support/malloc_counter.cpp)
target_link_libraries(test_sqp_allocation PRIVATE hc_sqp hc_test_support)

hc_add_test(test_receding_horizon ocp/test_receding_horizon.cpp)
target_link_libraries(test_receding_horizon PRIVATE hc_sqp hc_test_support)

hc_add_test(test_equality_projection ocp/test_equality_projection.cpp)
target_link_libraries(test_equality_projection PRIVATE hc_qp_hpipm hc_test_support proxsuite::proxsuite)

# Interposes malloc (allocation test inside).
hc_add_test(test_sqp_projection ocp/test_sqp_projection.cpp support/malloc_counter.cpp)
target_link_libraries(test_sqp_projection PRIVATE hc_sqp hc_test_support)

hc_add_test(test_qp_scaling ocp/test_qp_scaling.cpp support/malloc_counter.cpp)
target_link_libraries(test_qp_scaling PRIVATE hc_qp_hpipm hc_test_support)

# EXPERIMENTAL O2 (interposes malloc for the allocation test).
hc_add_test(test_nlp_ipm ocp/test_nlp_ipm.cpp support/malloc_counter.cpp)
target_link_libraries(test_nlp_ipm PRIVATE hc_nlp_ipm hc_test_support)

# M2/M3 (G1 standing problem): contact geometry and robot model.
hc_add_test(test_wrench_cone contact/test_wrench_cone.cpp)
target_link_libraries(test_wrench_cone PRIVATE hc_contact proxsuite::proxsuite)
hc_add_test(test_robot_model model/test_robot_model.cpp)
target_link_libraries(test_robot_model PRIVATE hc_model)
hc_add_test(test_centroidal_ocp mpc/test_centroidal_ocp.cpp)
target_link_libraries(test_centroidal_ocp PRIVATE hc_mpc hc_sqp hc_test_support)

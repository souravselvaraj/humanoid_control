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

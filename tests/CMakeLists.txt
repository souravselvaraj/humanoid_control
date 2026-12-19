# Test helper: one GoogleTest executable per file, discovered by CTest.
function(humanoid_add_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE GTest::gtest_main humanoid_warnings)
  target_compile_definitions(${name} PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
endfunction()

# Wall-clock paced tests: run alone (RUN_SERIAL), so that other tests do not perturb their timing.
function(humanoid_add_serial_test name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE GTest::gtest_main humanoid_warnings)
  target_compile_definitions(${name} PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60 PROPERTIES RUN_SERIAL TRUE)
endfunction()

# M0 smoke tests: verify that each pinned dependency builds, links and computes correctly.
humanoid_add_test(test_smoke_pinocchio smoke/test_smoke_pinocchio.cpp)
target_link_libraries(test_smoke_pinocchio PRIVATE pinocchio::pinocchio)

humanoid_add_test(test_smoke_qp smoke/test_smoke_qp.cpp)
target_link_libraries(test_smoke_qp PRIVATE hpipm proxsuite::proxsuite Eigen3::Eigen)

if(HC_WITH_MUJOCO)
  humanoid_add_test(test_smoke_mujoco smoke/test_smoke_mujoco.cpp)
  target_link_libraries(test_smoke_mujoco PRIVATE mujoco::mujoco)
  target_compile_definitions(test_smoke_mujoco PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
endif()

# humanoid_common: configuration files and the motor law.
humanoid_add_test(test_config humanoid_common/test_config.cpp)
target_link_libraries(test_config PRIVATE humanoid_common)

# humanoid_optimization (robot-independent solvers) and the shared test support library.
add_library(humanoid_test_support STATIC support/dense_qp.cpp support/random_ocp_qp.cpp support/qp_transforms.cpp)
target_include_directories(humanoid_test_support PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(humanoid_test_support PUBLIC humanoid_optimization Eigen3::Eigen PRIVATE humanoid_warnings)

humanoid_add_test(test_ocp_qp_hpipm humanoid_optimization/test_ocp_qp_hpipm.cpp)
target_link_libraries(test_ocp_qp_hpipm PRIVATE humanoid_optimization humanoid_test_support proxsuite::proxsuite)

humanoid_add_test(test_qp_failure_paths humanoid_optimization/test_qp_failure_paths.cpp)
target_link_libraries(test_qp_failure_paths PRIVATE humanoid_optimization humanoid_test_support)

# Interposes malloc: only in this executable (incompatible with sanitizer builds).
humanoid_add_test(test_qp_allocation humanoid_optimization/test_qp_allocation.cpp support/malloc_counter.cpp)
target_link_libraries(test_qp_allocation PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_problem_derivatives humanoid_optimization/test_problem_derivatives.cpp)
target_link_libraries(test_problem_derivatives PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_sqp humanoid_optimization/test_sqp.cpp)
target_link_libraries(test_sqp PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_sqp_allocation humanoid_optimization/test_sqp_allocation.cpp support/malloc_counter.cpp)
target_link_libraries(test_sqp_allocation PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_receding_horizon humanoid_optimization/test_receding_horizon.cpp)
target_link_libraries(test_receding_horizon PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_equality_projection humanoid_optimization/test_equality_projection.cpp)
target_link_libraries(test_equality_projection PRIVATE humanoid_optimization humanoid_test_support proxsuite::proxsuite)

# Interposes malloc (allocation test inside).
humanoid_add_test(test_sqp_projection humanoid_optimization/test_sqp_projection.cpp support/malloc_counter.cpp)
target_link_libraries(test_sqp_projection PRIVATE humanoid_optimization humanoid_test_support)

humanoid_add_test(test_qp_scaling humanoid_optimization/test_qp_scaling.cpp support/malloc_counter.cpp)
target_link_libraries(test_qp_scaling PRIVATE humanoid_optimization humanoid_test_support)

# EXPERIMENTAL O2, frozen (interposes malloc for the allocation test).
humanoid_add_test(test_nlp_ipm humanoid_optimization/test_nlp_ipm.cpp support/malloc_counter.cpp)
target_link_libraries(test_nlp_ipm PRIVATE humanoid_optimization_nlp_ipm humanoid_test_support)

# humanoid_contact, humanoid_model, humanoid_interface (G1 kinematic-centroidal problem).
humanoid_add_test(test_wrench_cone humanoid_contact/test_wrench_cone.cpp)
target_link_libraries(test_wrench_cone PRIVATE humanoid_contact proxsuite::proxsuite)
humanoid_add_test(test_robot_model humanoid_model/test_robot_model.cpp)
target_link_libraries(test_robot_model PRIVATE humanoid_model)
humanoid_add_test(test_centroidal_ocp humanoid_interface/test_centroidal_ocp.cpp)
target_link_libraries(test_centroidal_ocp PRIVATE humanoid_interface humanoid_optimization humanoid_test_support)
humanoid_add_test(test_centroidal_step humanoid_interface/test_centroidal_step.cpp)
target_link_libraries(test_centroidal_step PRIVATE humanoid_interface humanoid_optimization humanoid_test_support)

# humanoid_wbc: lexicographic core against an independent explicit-equality cascade.
humanoid_add_test(test_lexicographic humanoid_wbc/test_lexicographic.cpp)
target_link_libraries(test_lexicographic PRIVATE humanoid_wbc hpipm blasfeo)
humanoid_add_test(test_wbc humanoid_wbc/test_wbc.cpp)
target_link_libraries(test_wbc PRIVATE humanoid_wbc humanoid_model)

# humanoid_mujoco: Pinocchio vs MuJoCo model agreement (M2) and the lockstep plant (M3).
if(HC_WITH_MUJOCO)
  humanoid_add_test(test_model_agreement humanoid_mujoco/test_model_agreement.cpp)
  target_link_libraries(test_model_agreement PRIVATE humanoid_mujoco humanoid_model)
  target_compile_definitions(test_model_agreement PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
  humanoid_add_test(test_simulator humanoid_mujoco/test_simulator.cpp)
  target_link_libraries(test_simulator PRIVATE humanoid_mujoco humanoid_model)
  target_compile_definitions(test_simulator PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
endif()

# humanoid_controllers: WBC closed loop on the MuJoCo plant (ground truth).
if(HC_WITH_MUJOCO)
  humanoid_add_test(test_wbc_closed_loop humanoid_controllers/test_wbc_closed_loop.cpp)
  target_link_libraries(test_wbc_closed_loop PRIVATE humanoid_controllers humanoid_mujoco humanoid_safety)
  target_compile_definitions(test_wbc_closed_loop PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}")
endif()

# humanoid_planning
humanoid_add_test(test_gait_planner humanoid_planning/test_gait_planner.cpp)
target_link_libraries(test_gait_planner PRIVATE humanoid_planning)

# humanoid_mpc: conventions against Pinocchio's dynamics, policy sampling, the runner.
humanoid_add_test(test_mpc humanoid_mpc/test_mpc.cpp)
target_link_libraries(test_mpc PRIVATE humanoid_mpc)
humanoid_add_test(test_plan_dynamics humanoid_mpc/test_plan_dynamics.cpp)
target_link_libraries(test_plan_dynamics PRIVATE humanoid_mpc)
# D-053: heap allocations of warm MPC requests (MPC thread; measured, not asserted zero). Interposes malloc (no sanitizers).
humanoid_add_test(test_mpc_allocation humanoid_mpc/test_mpc_allocation.cpp support/malloc_counter.cpp)
target_link_libraries(test_mpc_allocation PRIVATE humanoid_mpc humanoid_test_support)

# humanoid_estimation: the contact-aided KF on the MuJoCo plant (IMU conventions; WBC on the estimate).
if(HC_WITH_MUJOCO)
  humanoid_add_test(test_kinematic_kf humanoid_estimation/test_kinematic_kf.cpp)
  target_link_libraries(test_kinematic_kf PRIVATE humanoid_estimation humanoid_controllers humanoid_mujoco)
  humanoid_add_test(test_error_state_ekf humanoid_estimation/test_error_state_ekf.cpp)
  target_link_libraries(test_error_state_ekf PRIVATE humanoid_estimation humanoid_controllers humanoid_mujoco)
  target_compile_definitions(test_kinematic_kf PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}")
  target_compile_definitions(test_error_state_ekf PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}")
endif()

# humanoid_safety: fault injection on the supervisor.
humanoid_add_test(test_safety_supervisor humanoid_safety/test_safety_supervisor.cpp)
target_link_libraries(test_safety_supervisor PRIVATE humanoid_safety)

# Real-time path: no heap allocation per tick (WBC, planner, policy sampling, KF, supervisor).
if(HC_WITH_MUJOCO)
  humanoid_add_serial_test(test_rt_allocation humanoid_controllers/test_rt_allocation.cpp support/malloc_counter.cpp)
  target_link_libraries(test_rt_allocation PRIVATE humanoid_controllers humanoid_estimation humanoid_safety humanoid_mujoco Threads::Threads)
  target_include_directories(test_rt_allocation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_definitions(test_rt_allocation PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}")
endif()

# humanoid_common: lock-free triple buffer (two-thread stress; ThreadSanitizer with the tsan preset).
humanoid_add_test(test_triple_buffer humanoid_common/test_triple_buffer.cpp)
target_link_libraries(test_triple_buffer PRIVATE humanoid_common Eigen3::Eigen)
find_package(Threads REQUIRED)
target_link_libraries(test_triple_buffer PRIVATE Threads::Threads)

# humanoid_common: persistent fork-join worker pool of the MPC's stage-parallel evaluation (D-053); also under TSan.
humanoid_add_test(test_worker_pool humanoid_common/test_worker_pool.cpp)
target_link_libraries(test_worker_pool PRIVATE humanoid_common Threads::Threads)

# Realtime scheduler (M8): MPC worker thread; also run under ThreadSanitizer (tsan preset).
if(HC_WITH_MUJOCO)
  humanoid_add_serial_test(test_realtime humanoid_controllers/test_realtime.cpp)
  target_link_libraries(test_realtime PRIVATE humanoid_controllers humanoid_mujoco humanoid_safety Threads::Threads)
  target_compile_definitions(test_realtime PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}")
endif()

# humanoid_hw: the SDK-free part of the hardware interface (M12): images, checksum, decoding, command certification.
humanoid_add_test(test_hw_wire humanoid_hw/test_hw_wire.cpp)
target_link_libraries(test_hw_wire PRIVATE humanoid_hw humanoid_model)

# The DDS side over loopback, against a simulated robot (needs the Unitree SDK2).
if(HC_WITH_SDK2)
  humanoid_add_serial_test(test_hw_dds humanoid_hw/test_hw_dds.cpp)
  target_link_libraries(test_hw_dds PRIVATE humanoid_hw_command humanoid_hw_observer unitree_sdk2)
  humanoid_add_serial_test(test_hw_ownership humanoid_hw/test_hw_ownership.cpp)
  target_link_libraries(test_hw_ownership PRIVATE humanoid_hw_simulated humanoid_hw_ownership humanoid_model)
  if(HC_ROBOT_NETWORK)  # D-074: the permissions, only on loopback (rehearsal) and with interfaces that do not exist
    humanoid_add_serial_test(test_robot_link humanoid_hw/test_robot_link.cpp)
    target_link_libraries(test_robot_link PRIVATE humanoid_hw_robot_link humanoid_hw_simulated humanoid_hw_ownership humanoid_model)
  endif()
  add_executable(stage2a_probe humanoid_hw/stage2a_probe.cpp)  # test only: scripts/stage2a_matrix.py
  target_link_libraries(stage2a_probe PRIVATE humanoid_hw_ownership humanoid_model humanoid_warnings)
  target_compile_definitions(stage2a_probe PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}")
endif()
humanoid_add_test(test_tick_pacer humanoid_hw/test_tick_pacer.cpp)
humanoid_add_test(test_launch_gate humanoid_hw/test_launch_gate.cpp)
humanoid_add_test(test_posture humanoid_hw/test_posture.cpp humanoid_hw/test_handover.cpp)
target_link_libraries(test_posture PRIVATE humanoid_hw)
target_link_libraries(test_launch_gate PRIVATE humanoid_hw)
humanoid_add_test(test_stage2a humanoid_hw/test_stage2a.cpp)
target_link_libraries(test_stage2a PRIVATE humanoid_hw humanoid_model)
target_link_libraries(test_tick_pacer PRIVATE humanoid_hw)
humanoid_add_test(test_hw_deployment humanoid_hw/test_hw_deployment.cpp)
target_link_libraries(test_hw_deployment PRIVATE humanoid_hw humanoid_model)
if(HC_WITH_MUJOCO)
  humanoid_add_test(test_hw_semantics humanoid_hw/test_hw_semantics.cpp)
  target_link_libraries(test_hw_semantics PRIVATE humanoid_hw humanoid_model humanoid_mujoco)
  target_compile_definitions(test_hw_semantics PRIVATE HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
endif()

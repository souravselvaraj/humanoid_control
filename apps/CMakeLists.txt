# Executable entry points (simulation only; never linked by control libraries).
add_executable(g1_sim g1_sim.cpp)
target_link_libraries(g1_sim PRIVATE humanoid_mujoco humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common humanoid_warnings)
target_compile_definitions(g1_sim PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}"
                                          HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")

add_executable(g1_mpc_sim g1_mpc_sim.cpp)
target_link_libraries(g1_mpc_sim PRIVATE humanoid_mujoco humanoid_hw humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common humanoid_warnings)
target_compile_definitions(g1_mpc_sim PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}"
                                              HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
find_package(Threads REQUIRED)
target_link_libraries(g1_mpc_sim PRIVATE Threads::Threads)

# The commissioning sequence in simulation (D-075): posture stage, supported start, handover; no SDK2.
add_executable(g1_commissioning_sim g1_commissioning_sim.cpp)
target_link_libraries(g1_commissioning_sim PRIVATE humanoid_mujoco humanoid_hw humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common humanoid_warnings Threads::Threads)
target_compile_definitions(g1_commissioning_sim PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}" HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")

# The estimator on recordings of the robot (D-071); no SDK2, no simulator.
add_executable(g1_estimator_replay g1_estimator_replay.cpp)
target_link_libraries(g1_estimator_replay PRIVATE humanoid_hw humanoid_estimation humanoid_model humanoid_common humanoid_warnings)

# M12 (HC_WITH_SDK2). g1_hw_observe links no motor-command code; g1_dds_control links no simulator. Commands stay on loopback,
# except in the robot build (HC_ROBOT_NETWORK, D-074, D-075): there g1_stage2a_damping, g1_posture and g1_dds_control link humanoid_hw_robot_link
# and accept --hardware behind their launch gate.
if(HC_WITH_SDK2)
  add_executable(g1_hw_observe g1_hw_observe.cpp)
  target_link_libraries(g1_hw_observe PRIVATE humanoid_hw_observer humanoid_model humanoid_common humanoid_warnings)
  add_executable(g1_dds_plant g1_dds_plant.cpp)
  target_link_libraries(g1_dds_plant PRIVATE humanoid_hw_simulated humanoid_hw_ownership humanoid_hw_command humanoid_mujoco humanoid_model humanoid_common humanoid_warnings)
  add_executable(g1_dds_control g1_dds_control.cpp)
  target_link_libraries(g1_dds_control PRIVATE humanoid_hw_ownership humanoid_hw_command humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common
                                               humanoid_warnings Threads::Threads)
  # Stage 2a (D-073): damping only; no controller, MPC, WBC, estimator or simulator. Ownership diagnostic: listens, and asks the
  # motion_switcher service (loopback only).
  add_executable(g1_stage2a_damping g1_stage2a_damping.cpp)
  target_link_libraries(g1_stage2a_damping PRIVATE humanoid_hw_ownership humanoid_model humanoid_common humanoid_warnings Threads::Threads)
  # Stages 2b and 3 (D-075): the posture stage and single-joint tests; no controller, MPC, WBC, estimator or simulator.
  add_executable(g1_posture g1_posture.cpp)
  target_link_libraries(g1_posture PRIVATE humanoid_hw_ownership humanoid_model humanoid_common humanoid_warnings Threads::Threads)
  # The release of the robot's motion controller in Developer Mode (D-075): CheckMode and ReleaseMode only, no motor command.
  add_executable(g1_release_mode g1_release_mode.cpp)
  target_link_libraries(g1_release_mode PRIVATE humanoid_hw_ownership humanoid_model humanoid_common humanoid_warnings Threads::Threads)
  add_executable(g1_hw_ownership g1_hw_ownership.cpp)
  target_link_libraries(g1_hw_ownership PRIVATE humanoid_hw_ownership humanoid_model humanoid_common humanoid_warnings Threads::Threads)
  foreach(t g1_hw_observe g1_dds_plant g1_dds_control g1_stage2a_damping g1_hw_ownership g1_posture g1_release_mode)
    target_compile_definitions(${t} PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}" HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
  endforeach()
  foreach(t g1_dds_control g1_stage2a_damping g1_posture g1_release_mode)
    if(HC_ROBOT_NETWORK)
      target_compile_definitions(${t} PRIVATE HC_ROBOT_NETWORK=1)
      target_link_libraries(${t} PRIVATE humanoid_hw_robot_link)
    else()
      target_compile_definitions(${t} PRIVATE HC_ROBOT_NETWORK=0)
    endif()
  endforeach()
endif()

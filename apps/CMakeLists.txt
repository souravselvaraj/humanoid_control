# Executable entry points (simulation only; never linked by control libraries).
add_executable(g1_sim g1_sim.cpp)
target_link_libraries(g1_sim PRIVATE humanoid_mujoco humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common humanoid_warnings)
target_compile_definitions(g1_sim PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}"
                                          HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")

add_executable(g1_mpc_sim g1_mpc_sim.cpp)
target_link_libraries(g1_mpc_sim PRIVATE humanoid_mujoco humanoid_controllers humanoid_estimation humanoid_safety humanoid_model humanoid_common humanoid_warnings)
target_compile_definitions(g1_mpc_sim PRIVATE HC_G1_DESCRIPTION_DIR="${HC_G1_DESCRIPTION_DIR}" HC_G1_CONFIG_DIR="${HC_G1_CONFIG_DIR}"
                                              HC_G1_MESH_DIR="${HC_G1_MESH_DIR}")
find_package(Threads REQUIRED)
target_link_libraries(g1_mpc_sim PRIVATE Threads::Threads)

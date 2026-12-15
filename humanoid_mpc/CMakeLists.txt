# MPC execution: the kinematic-centroidal MPC runner (O1 full-step RTI, D-021), its publication gate and
# the time-indexed policy handed to the WBC. Pinocchio; never MuJoCo.
add_library(humanoid_mpc src/plan_dynamics.cpp src/plan_gate.cpp src/policy.cpp src/centroidal_mpc.cpp)
target_include_directories(humanoid_mpc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_mpc PUBLIC humanoid_interface humanoid_planning humanoid_optimization humanoid_model PRIVATE humanoid_warnings)

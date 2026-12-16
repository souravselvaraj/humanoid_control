# Optimal-control problem formulations for the humanoid: the kinematic-centroidal OCP
# (CentroidalOcp : NonlinearOcp). Pinocchio; never MuJoCo. MPC execution belongs to humanoid_mpc.
add_library(humanoid_interface src/centroidal_ocp.cpp src/centroidal_step.cpp)
target_include_directories(humanoid_interface PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_interface PUBLIC humanoid_model humanoid_contact humanoid_optimization PRIVATE humanoid_warnings)

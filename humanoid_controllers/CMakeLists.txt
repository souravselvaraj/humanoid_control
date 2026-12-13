# Controller composition (control side only; never MuJoCo): WBC demonstrations with independent
# references (M4); centroidal MPC + WBC in lockstep (M7; threads in M8); the operational control tick
# (control_loop.hpp: observation check -> estimator -> state check -> controller -> supervisor).
add_library(humanoid_controllers src/wbc_demo_controller.cpp src/mpc_wbc_controller.cpp)
target_include_directories(humanoid_controllers PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_controllers PUBLIC humanoid_wbc humanoid_mpc humanoid_planning humanoid_estimation humanoid_safety humanoid_model humanoid_common
                      PRIVATE humanoid_warnings)
find_package(Threads REQUIRED)
target_link_libraries(humanoid_controllers PUBLIC Threads::Threads)  # realtime MPC worker (M8)

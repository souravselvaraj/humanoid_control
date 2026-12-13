# State estimation from the G1's sensors (encoders, pelvis IMU, kinematics; no force sensors): the
# contact-aided linear Kalman filter (M5). Pinocchio; never MuJoCo.
add_library(humanoid_estimation src/kinematic_kf.cpp)
target_include_directories(humanoid_estimation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_estimation PUBLIC humanoid_model humanoid_common PRIVATE humanoid_warnings)

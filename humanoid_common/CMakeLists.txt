# Canonical shared types (observation, motor command, robot and contact state), the RobotIO interface
# between controllers and robot backends, and the motor law. Header-only (Eigen); robot-independent.
add_library(humanoid_common INTERFACE)
target_include_directories(humanoid_common INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_common INTERFACE Eigen3::Eigen)

# Robot model (Pinocchio): dimension checks, sole frames, URDF limits, standing configuration,
# quaternion-order converters. Control libraries never link MuJoCo.
add_library(humanoid_model src/robot_model.cpp)
target_include_directories(humanoid_model PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_model PUBLIC pinocchio::pinocchio Eigen3::Eigen PRIVATE humanoid_warnings)

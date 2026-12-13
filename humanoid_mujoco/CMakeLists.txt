# Direct MuJoCo simulation backend (simulation only; control libraries never link this module):
# model loading with the fetched meshes, Pinocchio <-> MuJoCo state conventions (StateMap), and the
# lockstep plant Simulator (motor-law emulation, delays, hardware-equivalent sensors, ground truth).
add_library(humanoid_mujoco src/mujoco_model.cpp src/state_map.cpp src/simulator.cpp)
target_include_directories(humanoid_mujoco PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_mujoco PUBLIC humanoid_common mujoco::mujoco pinocchio::pinocchio Eigen3::Eigen PRIVATE humanoid_warnings)

# Gait planning for the two-foot G1 baseline: contact schedule, footholds, swing trajectories and CoM /
# heading references (robot-independent: foot poses in, references out). No Pinocchio model, no MuJoCo.
add_library(humanoid_planning src/gait_planner.cpp)
target_include_directories(humanoid_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_planning PUBLIC pinocchio::pinocchio PRIVATE humanoid_warnings)

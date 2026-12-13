# Safety supervisor (PLAN §9): independent of the MPC, the WBC solver and the GPU; common types only.
add_library(humanoid_safety src/safety_supervisor.cpp)
target_include_directories(humanoid_safety PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_safety PUBLIC humanoid_common Eigen3::Eigen PRIVATE humanoid_warnings)

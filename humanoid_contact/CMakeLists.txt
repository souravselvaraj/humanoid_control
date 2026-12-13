# Contact geometry (robot-independent, Eigen only): rectangular-sole wrench cone.
add_library(humanoid_contact src/wrench_cone.cpp)
target_include_directories(humanoid_contact PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_contact PUBLIC Eigen3::Eigen PRIVATE humanoid_warnings)

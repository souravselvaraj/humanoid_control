# Whole-body controller (CPU, torque level): lexicographic weighted least squares over hard physical
# constraints (MATHEMATICS §11), reusable tasks, weighted and strict hierarchical modes. Pinocchio; never
# MuJoCo.
add_library(humanoid_wbc src/lexicographic_solver.cpp src/sensitivity.cpp src/tasks.cpp src/whole_body_controller.cpp)
target_include_directories(humanoid_wbc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_wbc PUBLIC humanoid_optimization humanoid_model humanoid_contact humanoid_common PRIVATE humanoid_warnings)

# Controller composition (control side only; never MuJoCo): WBC demonstrations with independent
# references (M4); MPC + WBC integration later (M8).
add_library(humanoid_controllers src/wbc_demo_controller.cpp)
target_include_directories(humanoid_controllers PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(humanoid_controllers PUBLIC humanoid_wbc humanoid_model humanoid_common PRIVATE humanoid_warnings)

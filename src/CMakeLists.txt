# Robot-agnostic optimal-control layer (no Pinocchio, no MuJoCo).
add_library(hc_ocp ocp/ocp_qp.cpp)
target_include_directories(hc_ocp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_ocp PUBLIC Eigen3::Eigen PRIVATE hc_warnings)

# HPIPM backend for structured OCP-QPs.
add_library(hc_qp_hpipm qp/hpipm_ocp_solver.cpp)
target_include_directories(hc_qp_hpipm PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_qp_hpipm PUBLIC hc_ocp PRIVATE hpipm blasfeo hc_warnings)

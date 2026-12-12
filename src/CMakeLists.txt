# Robot-agnostic optimal-control layer (no Pinocchio, no MuJoCo).
add_library(hc_ocp ocp/ocp_qp.cpp ocp/equality_projection.cpp ocp/qp_scaling.cpp)
target_include_directories(hc_ocp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_ocp PUBLIC Eigen3::Eigen PRIVATE hc_warnings)

# HPIPM backend for structured OCP-QPs.
add_library(hc_qp_hpipm qp/hpipm_ocp_solver.cpp qp/projected_hpipm_solver.cpp qp/scaled_backend.cpp)
target_include_directories(hc_qp_hpipm PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_qp_hpipm PUBLIC hc_ocp PRIVATE hpipm blasfeo hc_warnings)

# Minimal multiple-shooting SQP on manifolds (robot-agnostic).
add_library(hc_sqp ocp/sqp_solver.cpp)
target_include_directories(hc_sqp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_sqp PUBLIC hc_ocp hc_qp_hpipm PRIVATE hc_warnings)

# EXPERIMENTAL (option O2): NLP-level primal-dual interior point (docs/MATHEMATICS.md §8).
add_library(hc_nlp_ipm ocp/nlp_ipm_solver.cpp)
target_include_directories(hc_nlp_ipm PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_nlp_ipm PUBLIC hc_sqp PRIVATE hc_warnings)

# Robot model (Pinocchio). Control libraries never link MuJoCo.
add_library(hc_model model/robot_model.cpp)
target_include_directories(hc_model PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_model PUBLIC pinocchio::pinocchio Eigen3::Eigen PRIVATE hc_warnings)

# Contact geometry (robot-agnostic, Eigen only).
add_library(hc_contact contact/wrench_cone.cpp)
target_include_directories(hc_contact PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_contact PUBLIC Eigen3::Eigen PRIVATE hc_warnings)

# G1 kinematic-centroidal MPC problem (Pinocchio; never MuJoCo).
add_library(hc_mpc mpc/centroidal_ocp.cpp)
target_include_directories(hc_mpc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(hc_mpc PUBLIC hc_model hc_contact hc_ocp PRIVATE hc_warnings)

# Robot-independent numerical optimization (no Pinocchio, no MuJoCo):
#   ocp/  structured OCP-QP data, independent KKT checker, equality projection (O1), Ruiz scaling,
#         NonlinearOcp interface, multiple-shooting SQP on manifolds;
#   qp/   HPIPM OCP backends (full, projected, scaled); dense inequality QP adapters (ProxQP, HPIPM dense)
#         for the whole-body controller.
add_library(humanoid_optimization
  src/ocp/ocp_qp.cpp src/ocp/equality_projection.cpp src/ocp/qp_scaling.cpp src/ocp/sqp_solver.cpp
  src/qp/hpipm_ocp_solver.cpp src/qp/projected_hpipm_solver.cpp src/qp/scaled_backend.cpp src/qp/dense_qp.cpp)
target_include_directories(humanoid_optimization PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
find_package(Threads REQUIRED)
# humanoid_common (header-only): the persistent stage worker pool (D-053).
target_link_libraries(humanoid_optimization PUBLIC Eigen3::Eigen humanoid_common Threads::Threads
                      PRIVATE hpipm blasfeo proxsuite::proxsuite humanoid_warnings)

# EXPERIMENTAL, frozen (option O2, D-021): NLP-level primal-dual interior point (docs/MATHEMATICS.md §8).
# A separate target so that production code cannot link it by accident.
add_library(humanoid_optimization_nlp_ipm src/ocp/nlp_ipm_solver.cpp)
target_link_libraries(humanoid_optimization_nlp_ipm PUBLIC humanoid_optimization PRIVATE humanoid_warnings)

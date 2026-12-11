# Mathematics

Derivations live here, each written before its module is implemented. This document currently covers only what exists: the global conventions (fixed now because every later module depends on them) and the structured QP used in M0.

## 1. Conventions
These are safety-critical. Every converter between conventions gets a round-trip unit test when it is implemented (M2).

| Item | Convention | Source / check |
|---|---|---|
| World frame W | z up, gravity g = (0, 0, −9.81) m/s² | — |
| Spatial motion vector | [linear; angular] | Pinocchio |
| Spatial force (wrench) | [f; τ] (force; moment about the stated reference point) | Pinocchio |
| Pinocchio free-flyer configuration | q_b = [p_WB ∈ R³; quaternion (x, y, z, w)] | `Eigen::Quaterniond::coeffs()` order |
| Pinocchio free-flyer velocity | v_b = [v; ω], both in the base (LOCAL) frame | Smoke test: with LOCAL base velocity, M[0:3, 0:3] = m I₃ |
| MuJoCo free joint | qpos = [p; quaternion (w, x, y, z)]; qvel = [world-frame linear; body-frame angular] | MuJoCo docs; converter test in M2 |
| Unitree IMU | quaternion (w, x, y, z); gyroscope and accelerometer in the IMU frame | SDK2 IDL and examples |
| Pelvis IMU pose (rev_1_0) | (0.04525, 0, −0.08339) m in `pelvis`, rpy = 0 | URDF `imu_in_pelvis` |
| Joint order | Pinocchio model order (depth-first; asserted in `test_smoke_pinocchio`) | Hardware slots are mapped by **name** |
| Units | SI: m, kg, s, rad, N, N·m | — |

The G1 model has nq = 30, nv = 29 and 23 actuated joints, asserted in both Pinocchio and MuJoCo smoke tests.

## 2. Structured OCP-QP (HPIPM form)
HPIPM solves, for stages k = 0…N:

  min Σₖ ½ [uₖ; xₖ]ᵀ [Rₖ Sₖ; Sₖᵀ Qₖ] [uₖ; xₖ] + rₖᵀuₖ + qₖᵀxₖ

subject to:

- **dynamics:** xₖ₊₁ = Aₖ xₖ + Bₖ uₖ + bₖ;
- **box constraints:** lbₖ ≤ [uₖ; xₖ]_idxb ≤ ubₖ (with per-row equality flags `idxbxe`/`idxbue`);
- **general constraints:** lgₖ ≤ Dₖ uₖ + Cₖ xₖ ≤ ugₖ (equality flags `idxge`);
- **soft constraints:** only if nsₖ > 0. With ns = 0 every constraint is hard.

Further properties:
- Dimensions may vary per stage. This is how contact schedules will be expressed (PLAN.md §6.4).
- Matrices are column-major. Sₖ is nu × nx.
- When ns = 0, the `idxs`/`idxs_rev` arguments of `d_ocp_qp_set_all` must be `NULL`. HPIPM copies nb+ng entries per stage from any non-NULL `idxs_rev`.

### Optimality certificate used in tests
For a convex QP (H ⪰ 0, H ≻ 0 on the feasible directions), a point satisfying the KKT conditions is a global minimizer. Given a candidate solution z*, the test does the following:

1. **Active set.** Collect the equality constraints A_eq z = b_eq and every inequality row with |cᵢᵀz* − boundᵢ| < 10⁻⁶.
2. **Exact solve.** Solve [H A_eᵀ; A_e 0][z; ν] = [−g; b_e] exactly (full-pivot LU).
   - Full rank is asserted. Rank deficiency means the active constraints are linearly dependent (LICQ fails) and the multipliers are not unique.
3. **Primal check.** z ≈ z* and the inactive inequalities hold.
4. **Dual check.** With stationarity H z + g + A_eᵀ ν = 0:
   - an active upper bound cᵀz ≤ u has ν = μ ≥ 0;
   - an active lower bound cᵀz ≥ l has ν = −μ ≤ 0.

   Correct signs complete the KKT certificate.

Degenerate vertices must be avoided in test design. In M0, the bound v_min = −0.4 coincided with eight saturated input steps (8 · dt · u_max = 0.4). The velocity bound was then implied by the active input bounds, and the KKT matrix was singular. The test uses v_min = −0.37.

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

## 3. QP optimality conditions used by the independent checker (`ocp::computeKktResiduals`)
The checker evaluates these conditions from our own `OcpQp` data and the returned primal and dual variables. It never uses HPIPM's internal residuals.

Signs follow HPIPM's convention, derived from `ocp_qp/x_ocp_qp_res.c` at 0.1.4. With z_k = [u_k; x_k], the Lagrangian is

  L = Σ_k J_k(z_k) + Σ_{k<N} π_kᵀ (A_k x_k + B_k u_k + b_k − x_{k+1}) − λ_lbᵀ(v − lb) − λ_ubᵀ(ub − v).

Here v is the vector of constraint row values (boxes and general rows), and λ ≥ 0.

**Residuals (all absolute, max-norm):**

| residual | definition | note |
|---|---|---|
| stationarity | R u + S x + r + Bᵀπ_k + Σ_rows ∂v/∂u (m_ub λ_ub − m_lb λ_lb) | for u |
| | Q x + Sᵀu + q + Aᵀπ_k − π_{k−1} + Σ_rows ∂v/∂x (m_ub λ_ub − m_lb λ_lb) | for x; not checked for an eliminated x₀ |
| dynamics | A x + B u + b − x_{k+1} | |
| initial state | x₀ − x̂₀ | x₀ is fixed |
| primal (inequality rows) | max(0, lb − v − s_l), max(0, v − s_u − ub) on active sides | |
| dual | max(0, −λ) on active sides | |
| complementarity | λ_lb (v + s_l − lb), λ_ub (ub + s_u − v) | |
| **equality rows** (both sides active, lb = ub) | \|v − lb\| | the net multiplier λ_ub − λ_lb is free; no per-side dual or complementarity check |
| soft rows | Z_l s_l + z_l − λ_lb − λ_ls = 0 (likewise upper); s ≥ 0, λ_ls ≥ 0, λ_ls s = 0 | slack stationarity, sign and complementarity |

- The masks m ∈ {0,1} remove inactive sides from every residual. HPIPM returns values for masked rows, and those values are meaningless.
- **Certificate.** For a convex QP (H ⪰ 0), all residuals ≈ 0 certify ε-optimality. For LQR this convention gives π_k = P_{k+1} x_{k+1} (the costate). The LQR test checks that relation against an analytical Riccati recursion.

### Initial-state elimination
x₀ = x̂₀ is not imposed as lb = ub bounds. The HPIPM wrapper removes x₀ from the decision variables (HPIPM nx₀ = 0) and folds it into stage 0:

- dynamics offset: b₀' = b₀ + A₀ x̂₀;
- input gradient: r₀' = r₀ + S₀ x̂₀;
- general constraint bounds: lg₀' = lg₀ − C₀ x̂₀ (and likewise ug₀').

Q₀ and q₀ only add a constant. A box on x₀ is therefore not allowed (`dims(0).nbx == 0`).

**Why.** lb = ub rows in an IPM give two one-sided multipliers that can individually grow large. Elimination is exact and removes nx variables.

## 4. Minimal SQP on manifolds (`ocp::SqpSolver`)
**Variables.** States x_k live on a manifold, stored as `nxq` numbers with tangent dimension ndx. Two maps connect storage and tangent space:

- retraction ⊕ : x ⊕ δ (`integrate`);
- its inverse ⊖ : x₁ ⊖ x₀ ∈ T_{x₀} (`difference`), with x₀ ⊕ (x₁ ⊖ x₀) = x₁.

Inputs u_k ∈ R^nu. The SQP step is (δx_k, δu_k). Updates are x_k ← x_k ⊕ α δx_k and u_k ← u_k + α δu_k.

### Multiple-shooting linearization
**Defect.** d_k = F(x_k, u_k) ⊖ x_{k+1} ∈ T_{x_{k+1}}, which is zero on a feasible trajectory.

**Jacobians.** We require x_{k+1} ⊕ δx_{k+1} = F(x_k ⊕ δx_k, u_k + δu_k). The problem supplies tangent-space Jacobians F_x and F_u, defined by

  F(x ⊕ δx, u + δu) ≈ F(x,u) ⊕ (F_x δx + F_u δu).

Taking ⊖ x_{k+1} and linearizing gives

  δx_{k+1} = J_d (F_x δx_k + F_u δu_k) + d_k,   J_d = ∂(y ⊖ x_{k+1})/∂y |_{y = F(x_k,u_k)}.

So A_k = J_d F_x, B_k = J_d F_u, b_k = d_k. In Euclidean space J_d = I.

**Initial state.** δx₀ = x̂ ⊖ x₀ is fixed and eliminated (§3).

**Cost (Gauss–Newton).** The problem returns the cost value, its gradient (g_x, g_u) in tangent coordinates, and a positive-semidefinite Gauss–Newton Hessian. Second derivatives of the constraints and residuals are omitted; this is stated, not hidden. Levenberg–Marquardt regularization ε I is added to Q and R. HPIPM's square-root Riccati needs positive-definite reduced Hessians.

**Constraints.**
- Boxes on u, and on Euclidean tangent coordinates of x, become δ-bounds lb − v ≤ δ ≤ ub − v.
- General rows lg ≤ g(x,u) ≤ ug become lg − g ≤ G_x δx + G_u δu ≤ ug − g.
- Masks pass through unchanged. They are time-varying and change no dimension.

### Step acceptance: ℓ1 exact-penalty merit with Armijo backtracking
  φ(z) = Σ_k ℓ_k(x_k,u_k) + Σ_soft (z_l s_l + ½ Z_l s_l² + …) + μ (‖x̂ ⊖ x₀‖₁ + Σ_k ‖d_k‖₁ + Σ_hard rows violation_ℓ1)

- **Soft rows** use their own penalty with the slack recomputed from the current violation. **Hard rows** (including equalities) use μ.
- **Penalty update (Powell):** μ_k = max(μ_min, κ‖λ_k‖∞, ½(μ_{k−1} + κ‖λ_k‖∞)) with κ = 1.1, reset to μ_min at every solve. Here λ collects π and the hard-row multipliers on active sides; for equality rows the net multiplier |λ_ub − λ_lb| is used.
  - Exact-penalty theory needs μ > ‖λ‖.
  - Unlike a monotone μ, this update does not let large multipliers from a poor initial guess (6.8e6 observed) inflate μ for the rest of the solve.
- **Directional derivative estimate:** D = Σ (g_xᵀδx + g_uᵀδu) − μ·h_hard(z) + Σ_soft z (s_QP − s(z)). For a QP direction satisfying the linearized constraints, D ≤ −Δᵀ H Δ − (μ − ‖λ‖∞) h(z) ≤ 0.
- **Acceptance:** α is accepted if φ(z ⊕ αΔ) ≤ φ(z) + η α D + ε_φ, with η = 10⁻⁴ and α halved up to a bounded number of trials.
  - ε_φ = 100·ε_mach·(Σ|ℓ_k| + soft terms + μ·(Σ‖F_k‖₁ + ‖x_{k+1}‖₁ + Σ|row values|) + 1) bounds the rounding error of evaluating φ.
  - Without it, Armijo fails near convergence: the predicted decrease falls below the noise, which is dominated by μ times the rounding error of the defects. This was observed in M1.
- If no α is accepted, the iteration fails. A step is never forced.

### Convergence: QP versus NLP (reported separately)
1. **QP subproblem convergence.** HPIPM status SUCCESS **and** the independent checker (§3) passes on the QP solution. Otherwise the SQP stops with `QpFailure`, and no trajectory is published.
2. **NLP convergence.** At the new iterate the problem is linearized again. The NLP KKT residuals equal the QP KKT residuals of that linearization evaluated at Δ = 0, using the multipliers of the last QP (soft slacks recomputed from the current violation).
   - The Hessian, and therefore the Gauss–Newton approximation and the regularization, multiply Δ = 0 and drop out.
   - What remains is exactly the NLP stationarity ∇J + ∇cᵀλ, plus the nonlinear defects, initial-state residual, constraint violation and complementarity.
   - On manifolds, stationarity is exact only once the defects vanish; defects are checked first.
3. **Modes.**
   - **Full SQP** (initialization and offline testing): iterate until all NLP residuals are below tolerance → `Converged`.
   - **RTI / iteration-limited**: stop after a fixed number of iterations → `IterationLimit`, with the same residuals reported. Whether that is sufficient is a closed-loop question, measured, not assumed (BENCHMARKS.md).

### Soft (relaxed) constraints in the SQP
A soft row lb − s_l ≤ v ≤ ub + s_u with s ≥ 0 adds z_l s_l + ½ Z_l s_l² (and likewise for the upper side) to the cost. Small Z > 0 regularizes HPIPM.

- The QP receives the slacks explicitly.
- **The merit charges the soft penalty on the current violation**, so soft rows are not multiplied by μ.
- **The NLP residuals recompute each slack from the current violation of active sides only.** A masked side has no slack.
- The largest slack is reported as `max_soft_slack`. Relaxation is never hidden: the test compares it with the violation measured on an independent rollout.

Measured cost in M1: exact-ℓ1 soft rows raise HPIPM's iteration count from about 6–15 to 41–66 on the pendulum.

## 5. Preparation for contact switching (M1 scope)
- **Fixed dimensions per stage, activation by masks.** Contact-mode changes alter only mask values and bounds, so no memory is reallocated. This is verified by a malloc-interposition test at nx = nu = 35 across a schedule change with a warm start.
- **Equalities are rows with lb = ub** on both active sides. HPIPM's interior point handles them in BALANCE/ROBUST mode at tolerance 1e-8 (D-011).
- **Dependent equalities.** (Nearly) dependent active equality rows make the interior point diverge (D-012). Before solving, `maskDependentEqualityRows` computes a per-stage column-pivoted QR of the active rows [C D] and masks the dependent ones. Each dropped row must hold on the solution, since it is redundant only if consistent.
- **Warm start across a mode change.** A primal or primal-dual guess from the previous mode converges to the same solution as a cold start. In the primal-dual case the wrapper recomputes the IPM slacks t from the guess.
- **Not in M1.** Contact dynamics, wrench cones and stabilized stance constraints come in M6/M7.

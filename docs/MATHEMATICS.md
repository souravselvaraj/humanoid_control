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

### Work that full-step RTI does not need (D-053)
One SQP iteration from an evaluated, linearized iterate z costs: QP (projection, HPIPM, recovery, independent KKT check), the step z⁺ = z ⊕ Δ, and then the work below. Each removal leaves every iterate bitwise unchanged.

| computation | used for | full step (`line_search = false`) |
|---|---|---|
| penalty μ, merit φ(z), directional derivative D | the Armijo test | **not computed**: the step is taken whatever φ is |
| value evaluation at the trial point z⁺ | φ(z⁺) for Armijo; finiteness of z⁺ | **not computed**: the derivative pass at z⁺ (next iteration) evaluates the same values; after the last iteration the gate does |
| derivative pass, linearization at z⁺ | the next iteration's QP | kept for every iteration that continues |
| NLP residuals at z⁺ (KKT check of the linearization at Δ = 0) | convergence test, reported residuals | kept for intermediate iterations (the convergence test can end an SQP early); **not computed after the last one** when `final_linearization` is off |

- **Last iteration.** With `final_linearization` off, `solve()` returns z⁺ with status `IterationLimit` and `residuals_valid = false`. Nothing about z⁺ is claimed by the solver. The MPC's gate (§14) evaluates z⁺ itself (dynamics defects F(x_k, u_k) ⊖ x_{k+1} and every original constraint, nonlinearly) and is the certificate; it never used the solver's residuals. The cold start keeps the final linearization: its convergence test needs it.
- **Resuming.** In full-step RTI the only state carried from one iteration to the next is the trajectory z. The QP is solved without warm start and the multipliers enter only φ (unused) and the residuals (diagnostic). So calling `solve()` again on the returned z first evaluates exactly the linearization the previous call skipped, and k₁ + k₂ iterations in two calls equal k₁ + k₂ iterations in one call, bitwise (test `ParallelMpc.ResumedSolveEqualsOneLongerSolve`). Adaptive RTI previously computed that linearization twice.
- **Finiteness.** A non-finite trial point is caught by the next derivative pass (`EvaluationFailure`) or, after the last iteration, by the gate (`non_finite`, which now also marks the plan unusable as a warm start). Before, the trial evaluation returned `LineSearchFailure`. In both cases the plan is rejected and the next tick re-seeds.
- **Pass counts per warm tick** (derivative / value / gate): RTI-1 2 / 1 / 1 → 1 / 0 / 1; RTI-2 3 / 2 / 1 → 2 / 0 / 1.

### Stage-parallel evaluation (D-053)
The per-stage work of an iteration is independent across stages: stage evaluation (Pinocchio, one `pinocchio::Data` per stage), linearization (A_k = J_d F_x, B_k = J_d F_u, bounds), equality projection and its recovery (per-stage QR of the input Jacobian), the KKT check (per-stage residual maxima) and the gate's nonlinear evaluations. The Riccati recursion inside HPIPM is sequential and stays serial.
- A persistent fork-join pool (`common::WorkerPool`) runs each phase as one region. Stage k runs on participant k mod T, writes only stage-k storage, and every cross-stage quantity (status, counters, residual maxima, the gate's first failing criterion) is reduced afterwards in stage order. The result is therefore independent of timing and equal to the serial loop (test `ParallelMpc.StageParallelPlansAreBitwiseEqualToSerial`, exact equality).
- Regions do not overlap: linearize(k) writes the problem's stage-(k+1) scratch through `differenceJacobian`, which evaluate(k+1) also uses, so evaluation and linearization are separate regions. The gate runs after the solver's regions have joined.
- The KKT checker's objective (a diagnostic, never used for acceptance) is now the sum of per-stage sums, so its last bits differ from the old running sum. Every residual maximum is unchanged.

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

## 6. Equality elimination by projection (option O1; `ocp::EqualityProjection`)
**Motivation (measured, D-016).** HPIPM treats each lb = ub row as two inequalities. Their multipliers make about 1 IPM iteration in 5 fall back to an LQ factorization, plus iterative refinement. Each iteration then costs about 4 Riccati-equivalents instead of about 2. Eliminating the input-dependent equalities removes this cost and reduces nu.

**Scope.** Each stage k < N is treated on its own, on the *linearized* QP (§2–3), so the transform is exact for the QP. The full QP keeps its masks; the reduced QP contains only active rows.

### Row classification (per stage)
Every active row (at least one side unmasked) falls into exactly one class:

| class | condition | treatment |
|---|---|---|
| F: fixed input | box-u row, both sides active, lbu = ubu, not soft | u_i = c_i := lbu_i (variable fixing, exact, no factorization) |
| E: input equality | general row, both sides active, lg = ug, not soft, D_i ≠ 0 | projected (below) |
| I: everything else | inequalities (one- or two-sided), soft rows, box-x rows, state-only equality rows | kept as rows of the reduced QP |

Inactive rows (both sides masked) are removed.

### Projection of E
**Inputs.**
- Partition the free inputs into J (columns where some E row has D_ij ≠ 0, tested exactly) and O (the rest). Inputs in O keep their own coordinates, so their boxes stay boxes.
- Normalize each E row by n_i = ‖[C_i D_i]‖₂, so the rank test compares directions, not units: Ĉ_i = C_i/n_i, D̂_i = D_i/n_i, ê_i = (lg_i − D_{i,F} c)/n_i. Row scaling does not change the solution set.

**Rank-revealing factorization.** Column-pivoted Householder QR of D̂_{E,J}ᵀ (|J| × |E|):

  D̂_{E,J}ᵀ Π = Q [R₁₁ R₁₂; 0 R₂₂], rank r = #{j : |R_jj| > τ |R₀₀|} (τ = `rank_tol`, default 1e-6).

- The first r pivoted rows S are independent and give D̂_{S,J}ᵀ = Q₁R₁₁, with Q = [Q₁ Q₂].
- Q₂ (|J| × (|J|−r)) spans the null space of D̂_{S,J}.

**Parametrization.** u_J = Q₂ũ_J + K_J x + k_J. The constraint D̂_S u_J + Ĉ_S x = ê_S requires R₁₁ᵀ Q₁ᵀ u_J = ê_S − Ĉ_S x. Hence

  K_J = −Q₁ R₁₁⁻ᵀ Ĉ_S,  k_J = Q₁ R₁₁⁻ᵀ ê_S

R₁₁⁻ᵀ is applied by forward substitution; no inverse is formed. Collecting all inputs:

  u = P ũ + K x + k,  ũ = [ũ_J; u_O],  P = [E_J Q₂, E_O],  K = E_J K_J,  k = E_J k_J + E_F c

Here E_• are column selections. The bound ‖K_J‖ ≤ ‖Ĉ_S‖/σ_min(R₁₁) ≤ 1/(τ |R₀₀|) for unit-norm rows. τ therefore bounds the amplification that the elimination introduces.

**Dependent rows** (E \ S, numerically in the row space of D̂_S): substituting the parametrization leaves a row in (x, ũ):

  (Ĉ_i + D̂_{i,J}K_J) x + D̂_{i,J}Q₂ ũ_J = ê_i − D̂_{i,J}k_J,  with D̂_{i,J}Q₂ ≈ 0

The coefficient vector (c_x, c_u) is the distance of the unit row [Ĉ_i D̂_i] from the span of the selected rows. The same threshold τ therefore decides whether the *whole* row is numerically dependent; D-012 uses the same rule. Each dependent row is classified as follows, and none is dropped silently:
- **redundant:** ‖(c_x, c_u)‖_∞ ≤ τ and the constant |c| ≤ τ_c (`redundancy_tol`, default 1e-6). Dropped. Its residual on the recovered solution is part of the independent KKT check of the *full* QP, so a wrong drop is rejected, not hidden.
- **inconsistent:** ‖(c_x, c_u)‖_∞ ≤ τ but |c| > τ_c. Status `InconsistentEquality`; HPIPM is not called.
- **state equality:** otherwise. Kept *exactly* as a general equality row of the reduced QP (lb = ub), and reported. At stage 0 (x fixed) such a row is a constant check (|c_x x̂₀ − c| ≤ τ_c: dropped; otherwise inconsistent).

Why not keep nearly redundant rows: a kept row with coefficients of order τ is nearly linearly dependent on the eliminated rows. That makes the interior point's multipliers diverge (measured: MaxIterations at noise 1e-8). Dropping it and verifying the result is the only route that can succeed, and the verification makes it safe.

**Transformed stage data** (cost ½uᵀRu + uᵀSx + ½xᵀQx + rᵀu + qᵀx; constants dropped):

| quantity | reduced |
|---|---|
| cost | R̃ = PᵀRP, S̃ = Pᵀ(RK + S), Q̃ = Q + KᵀRK + KᵀS + SᵀK, r̃ = Pᵀ(Rk + r), q̃ = q + Kᵀ(Rk + r) + Sᵀk |
| dynamics | Ã = A + BK, B̃ = BP, b̃ = b + Bk |
| general rows | C̃ = C + DK, D̃ = DP, bounds − Dk |
| box-u row on i ∈ O | box on its ũ coordinate (bounds unchanged) |
| box-u row on i ∈ J | general row: C̃ = K_i·, D̃ = P_i·, bounds − k_i |
| box-u inequality on i ∈ F | constant: dropped if c_i is within its bounds, otherwise inconsistent |
| box-x rows | unchanged |

R̃ ≻ 0 whenever R ≻ 0, because P has orthonormal columns. Products with P are formed blockwise: identity on O, Q₂ on J.

### Recovery (primal and dual) and why the full KKT conditions then hold
- **Primal:** u = Pũ + Kx + k.
- **Dynamics multipliers π, and multipliers of kept rows:** unchanged, because they are the same constraints.
- **Input-equality multipliers.** Let g_u be the full u-stationarity residual without the E and F terms (Ru + Sx + r + Bᵀπ + kept-row terms). The full condition is g_u + D_Sᵀν_S + Σ_{i∈F} e_i ν_i = 0.
  - On O it holds by reduced stationarity.
  - On J: Q₁R₁₁ν̂_S = −g_{u,J}. Hence R₁₁ν̂_S = −Q₁ᵀg_{u,J} (back substitution), with ν_i = ν̂_i/n_i. The remaining component Q₂ᵀg_{u,J} = 0 is the reduced stationarity.
  - On F: ν_i = −(g_u + D_Sᵀν_S)_i.
  - Redundant rows get ν = 0. A net multiplier ν is split as λ_ug = max(ν, 0), λ_lg = max(−ν, 0).
- **x-stationarity.** Reduced x-stationarity equals [full x-stationarity without the E terms] + Kᵀ[g_u + F terms]. Moreover D̂_{S,J}K_J = −Ĉ_S and Kᵀe_i = 0 for i ∈ F. The full x-stationarity including C_Sᵀν_S therefore holds exactly.

**Acceptance.** The recovered solution is checked by the unchanged independent `KktChecker` on the *full* QP, in original coordinates. That covers stationarity, dynamics, equalities (including dropped rows), inequalities, signs and complementarity. Projection therefore cannot hide an error.

**Warm start.** The guess is kept in original coordinates and mapped on every solve: ũ_J = Q₂ᵀ(u_J − K_J x − k_J), u_O unchanged. This is exact when u satisfies E, and it is independent of the basis Q₂ chosen at the previous solve.

**Dimensions.** nũ = nu − |F| − r and ng̃ = #kept general rows + #box-u rows on J. They change with the contact mode. The HPIPM structures are re-created in place in buffers sized for the maximum dimensions (no heap allocation; HPIPM memsize is monotone in every dimension). This happens only when the per-stage dimension pattern changes, and its cost is part of the measured QP latency.

## 7. Structure-preserving scaling of the OCP-QP (`ocp::QpScaling`)
**Goal.** Solve an equivalent, better-conditioned QP, then judge the result in the *original* units with unchanged tolerances. Loosening the tolerances is not the fix.

**Change of variables.** Per stage, with positive diagonal factors and a cost factor c > 0:
- u_k = D_u,k ũ_k and x_k = D_x,k x̃_k, with D_x,0 = I (x₀ is eliminated);
- general rows multiplied by E_k = diag(e_r);
- objective multiplied by c.

Every transformed quantity follows directly; divisions are by positive diagonal entries:

| quantity | scaled |
|---|---|
| cost | R̃ = c D_u R D_u, S̃ = c D_u S D_x, Q̃ = c D_x Q D_x, r̃ = c D_u r, q̃ = c D_x q |
| dynamics | Ã = D_x,k+1⁻¹ A D_x,k, B̃ = D_x,k+1⁻¹ B D_u,k, b̃ = D_x,k+1⁻¹ b (each dynamics row is tied to its state's scaling, so the coefficient of x̃_{k+1} stays 1) |
| boxes | bounds divided by the variable's factor (boxes stay boxes) |
| general rows | C̃ = E C D_x, D̃ = E D D_u, bounds multiplied by e_r |
| soft rows | the row value is multiplied by ρ (ρ = e_r for general rows, 1/d for boxes), so slack s̃ = ρ s and penalties z̃ = c z/ρ, Z̃ = c Z/ρ² |

Masks, indices and dimensions are unchanged.

**Recovering the solution.** From the scaled Lagrangian c·L(D z̃):
- primal: u = D_u ũ, x = D_x x̃, s = s̃/ρ;
- dynamics multipliers: π_k = D_x,k+1⁻¹ π̃_k / c;
- row multipliers: λ = ρ λ̃ / c, with the same ρ as the row;
- slack-bound multipliers: λ_s = ρ λ̃_s / c.

These substitutions map the scaled KKT system exactly onto the original one. The independent checker therefore evaluates the original residuals.

**Choice of factors: modified Ruiz equilibration** (Ruiz 2001; OSQP's variant with cost scaling), restricted to diagonal, stage-wise factors so that HPIPM's structure is preserved. Each iteration does the following:
1. Compute the ∞-norm of every variable column of the KKT matrix: its Hessian column ([R; Sᵀ] for u, [S; Q] for x), its column in its own stage's dynamics (B or A), and its coefficients in active general rows. Active boxes contribute 1. The x̃_{k+1} coefficient of the tied dynamics row is invariant and excluded.
2. Update d ← d/√n, clamped to [10⁻⁴, 10⁴].
3. Scale each active general row by e ← e/√‖row‖_∞.

After a fixed number of iterations (default 10), c = 1/max(mean column norm of H̃, ‖g̃‖_∞), clamped to [10⁻⁴, 10⁴]. The factors are computed from the QP data only; nothing generator-specific, such as the synthetic state scaling T, is used.

**Limitation (stated).** Dynamics rows cannot be equilibrated independently of their state, because the tie preserves HPIPM's structure. The scaling is therefore not a full Ruiz equilibration of the KKT matrix.

## 8. NLP-level primal-dual interior point (option O2, EXPERIMENTAL; `ocp::NlpIpmSolver`)
**Design reference.** The design follows OCS2's `IpmSolver` (BSD-3, `ocs2_ipm` @2638675). The algorithmic structure was studied there and re-derived here; no code was copied. OCS2's code cannot be reused without `ocs2_core`, `ocs2_oc` and catkin.

### Problem
Every active, non-equality side i of a box or general row becomes h_i(x,u) ≥ 0:
- lower side: h_i = v_i − lb_i;
- upper side: h_i = ub_i − v_i.

Slacks s_i > 0 and duals λ_i > 0 are introduced. For barrier parameter μ > 0:

  min Σ_k ℓ_k(x_k, u_k) − μ Σ_i log s_i  s.t. dynamics, x₀ = x̂₀, equality rows, h(x,u) − s = 0

Equality rows (lb = ub) stay equalities and are eliminated in the Newton step exactly as in §6. Soft rows are not supported by the prototype.

### Newton step (Gauss-Newton Hessian of ℓ; constraint curvature omitted, as in the SQP)
Let G_i be the gradient of h_i in the tangent coordinates (Δu, Δx). The linearized slack equation and the perturbed complementarity S Λ = μ give:

  Δs = h + GΔz − s,  Δλ = (μ − λ∘(s + Δs)) ⊘ s

Substituting Δλ into the stationarity H Δz + ∇ℓ − Gᵀ(λ + Δλ) + (dynamics and equality terms) = 0 yields a **condensed LQ problem with no inequality rows**:

  H̃ = H + Gᵀ diag(λ ⊘ s) G,  g̃ = ∇ℓ − Gᵀλ + Gᵀ[(λ∘h − μ) ⊘ s]

This agrees with OCS2's `condenseIneqConstraints`. The LQ problem keeps the dynamics and the equality rows: it goes through the projected backend (§6), which costs one Riccati factorization and no IPM iterations. Its π are the new dynamics multipliers and its recovered equality multipliers are the new ν. The step is checked by the independent KKT checker on the condensed QP. That matters because λ/s degrades conditioning as μ → 0.

### Step length
- Fraction to boundary (τ = 0.995): α_s = max{α ≤ 1 : s + αΔs ≥ (1−τ)s}, and likewise α_λ.
- Primal line search from α_s on the ℓ1 barrier merit

  φ = Σℓ − μ Σ log s + ν (‖defects‖₁ + ‖x₀ − x̂₀‖₁ + ‖equalities‖₁ + ‖h − s‖₁)

  with Armijo condition φ(α) ≤ φ(0) + η α D + rounding allowance, where D = ∇ℓᵀΔz − μ Σ Δs_i/s_i − ν‖c‖₁ (Newton directional derivative of the ℓ1 penalty).
- The penalty ν uses Powell's update on max |π|, |ν_eq|, |λ| (§4).
- Duals: λ ← λ + min(α, α_λ) Δλ (OCS2's `usePrimalStepSizeForDual`).

### Barrier parameter
μ starts at μ₀ = 10⁻² (OCS2/IPOPT value). It decreases by μ ← max(μ_target, min(κ μ, μ^θ)), with κ = 0.2 and θ = 1.5, whenever the barrier-problem error is small:

  E_μ = max(stationarity, ‖defects, equalities, h − s‖_∞, ‖s∘λ − μ‖_∞) ≤ κ_ε μ  (κ_ε = 10)

**Warm start across MPC ticks.** s, λ and μ are kept and shifted with the trajectory. Keeping μ versus resetting it is an experiment (§ BENCHMARKS).

### Convergence (identical to the SQP, §4)
The NLP residuals are evaluated by the same `KktChecker`, on the same linearization at Δ = 0. Multipliers: π, the equality ν, and λ assigned to the lower or upper side of each row. Inequality feasibility and complementarity |λ_i h_i| are evaluated from the **constraint values h(x,u) at the iterate, never from the slacks**. Strictly positive slacks do not by themselves establish nonlinear feasibility. Convergence to the same tolerances requires μ_target ≪ tol_comp. The default μ_target is 1e-9.

**Initialization** (IPOPT/OCS2): s = (1 + 0.01)·max(h, 10⁻⁴), λ = (1 + 0.01)·max(μ/s, 10⁻⁴).

## 9. Minimal G1 kinematic-centroidal standing problem (`mpc::CentroidalOcp`)
### Model
Pinocchio model from `g1_23dof_rev_1_0.urdf` with a free-flyer root: nq = 30, nv = 29, 23 actuated joints in Pinocchio order. m is the total mass; g = (0, 0, −9.81). The centroidal momentum h_G = A_G(q) v is taken at the CoM in world-aligned axes and ordered [linear; angular] (Pinocchio).

**State and input.**
- x = (h̄ = h_G/m ∈ R⁶, q ∈ Q). Storage is 36 values; the tangent (δh̄, δq) is 35.
- u = (w_L, w_R, v_j). Each w_i = [f_i; τ_i] ∈ R⁶ is the contact wrench in **world axes** (flat ground: surface frame S = world) about the **sole reference point** p_i. The reference point is (0.035, 0, −0.035) in `ankle_roll_link` (PLAN §6.3). v_j ∈ R²³.

**Dynamics** (explicit Euler, dt):
- h̄⁺ = h̄ + dt [g + (1/m) Σ f_i ; (1/m) Σ ((p_i(q) − c(q)) × f_i + τ_i)]
- v_b = A_b(q)⁻¹ (m h̄ − A_j(q) v_j), solved by LU of the 6×6 block (no inverse)
- q⁺ = q ⊕ dt [v_b; v_j]

**Tangent Jacobians** (all Pinocchio Jacobians in the free-flyer's local tangent; J_p,i is the sole-point Jacobian, linear part, LOCAL_WORLD_ALIGNED; J_c the CoM Jacobian; dh_dq = ∂(A_G(q) v)/∂q at fixed v from `computeCentroidalDynamicsDerivatives`):

| block | expression |
|---|---|
| ∂h̄⁺/∂h̄ | I |
| ∂h̄⁺_ang/∂δq | (dt/m) Σ −[f_i]× (J_p,i − J_c) |
| ∂h̄⁺/∂f_i | (dt/m)[I; [p_i − c]×] |
| ∂h̄⁺/∂τ_i | (dt/m)[0; I] |
| ∂v/∂h̄ | [m A_b⁻¹; 0] |
| ∂v/∂v_j | [−A_b⁻¹A_j; I] |
| ∂v/∂δq | [−A_b⁻¹ dh_dq; 0] |
| ∂δq⁺/∂δq | D₀ + D₁ dt ∂v/∂δq, with D₀, D₁ = `dIntegrate`(q, dt v) w.r.t. its arguments |
| ∂δq⁺/∂(h̄, v_j) | D₁ dt ∂v/∂(h̄, v_j) |

Every block is checked against central finite differences on the manifold.

### Contact (stance foot i, anchor pose (p_A, R_A))
**Stabilized stance kinematics, 6 equality rows in the sole frame (LOCAL):**

  J_i(q) v + K_c e_i = 0,  e_i = [R_iᵀ(p_i − p_A); log₃(R_Aᵀ R_i)]

∂/∂δq = ∂(J_i v)/∂q|_v (`getFrameVelocityDerivatives`, LOCAL) + J_i ∂v/∂δq + K_c ∂e_i/∂δq, where:
- ∂e_pos/∂δq = J_lin + [e_pos]× J_ang;
- ∂e_rot/∂δq = Jlog₃(R_Aᵀ R_i) J_ang (LOCAL Jacobian rows).

**Contact wrench cone, 16 rows, rectangle half-lengths X, Y about its centre.** The friction pyramid has coefficient μ̃ = μ/√2, inscribed in the Coulomb cone (inner approximation). Rows (f_z ≥ 0 is implied):

| rows | count |
|---|---|
| \|f_x\| ≤ μ̃ f_z, \|f_y\| ≤ μ̃ f_z | 4 |
| \|τ_x\| ≤ Y f_z, \|τ_y\| ≤ X f_z (CoP) | 4 |
| τ_min ≤ τ_z ≤ τ_max, with τ_min = −μ̃(X+Y)f_z + \|Y f_x − μ̃ τ_x\| + \|X f_y − μ̃ τ_y\| and τ_max = μ̃(X+Y)f_z − \|Y f_x + μ̃ τ_x\| − \|X f_y + μ̃ τ_y\|, each absolute value expanded into its sign cases (Caron et al., ICRA 2015) | 8 |

- The rows are derived for a wrench expressed in sole axes. With a flat sole on flat ground (a standing problem), sole axes = world axes up to yaw. The anchor yaw is applied by rotating f and τ into the anchor frame.
- **The test establishes the row set as exactly the set of wrenches generated by pyramid-bounded corner forces:**
  - *soundness:* every sampled corner-force combination satisfies the rows;
  - *completeness:* every sampled row-feasible wrench is generated by some corner forces (ProxQP feasibility).
- Rows are divided by m g, so they are dimensionless.
- **Swing foot:** w_i = 0 (box equality), no stance rows, and one row on the sole vertical velocity (world): ż_i = ż_ref + k_z(z_ref − z_i).
- **Per-stage foot targets** (walking; `setFoothold`, `setSwingTarget`). Each stage k and foot i has a target pose T_ki.
  - In a stance stage it is the **foothold**, used by the stance rows and the cone axes.
  - In a swing stage it is the **swing target** with velocity ṗ_ref. Then z_ref = (T_ki)_z, ż_ref = (ṗ_ref)_z, and the swing cost tracks T_ki in position and orientation.
  - `setAnchor` and `setSwingReference(k, side, z, ż)` remain as conveniences (target = stage-k foothold raised by z).
  - Before this change, the vertical row took z_ref as absolute and the cost as relative to the anchor. The two agreed only because the standing soles are at z = 0; both now use the absolute target.

### Cost (Gauss–Newton)
- Stage cost: Σ_k ‖W_x (x_k ⊖ x_ref)‖² + ‖W_u (u_k − u_ref)‖², where W = diag(1/σ) with physical tolerances σ.
- Terminal cost: 10× the state term.
- u_ref is the gravity-compensating split: f_i = (0, 0, m g/2) and τ_i = −(p_i − c) × f_i, so the total moment about the CoM vanishes.
- **Swing-foot pose tracking** (stages k < N with foot i in swing; PLAN §4, soft by design):
  - ½‖r_p‖²/σ_sp² + ½‖r_o‖²/σ_so², where r_p = p_i − (p_A + z_ref e_z) in world axes and r_o = log₃(R_Aᵀ R_i) in sole axes;
  - σ_sp = 5 mm, σ_so = 0.02 rad;
  - Gauss–Newton terms: ∂r_p/∂δq = J_LWA,lin and ∂r_o/∂δq = Jlog₃(R_Aᵀ R_i) J_LOCAL,ang, the same blocks as the stance error e;
  - the gradient is checked by central finite differences on a swing stage.

  Without it, nothing holds the swing sole except its vertical velocity row. In the step-in-place trace it wandered 126 mm laterally and rolled 0.30 rad. It landed 43 mm and 125 mrad off the anchor, and the stabilized stance rows then dragged the loaded foot back at K_c e ≈ 0.43 m/s (DECISIONS D-020, amendment).

### Event-triggered adaptive RTI (D-052; off by default)
RTI with `iterations` SQP iterations per tick (1) is the baseline. Up to `adaptive_iterations` more are taken in a tick when either:
- the contact modes of stages 0..2 differ from the warm start's (an accepted early or late touchdown makes the planner's clock jump; a planned lift-off is already in the shifted warm start); or
- the gate rejects the plan on a dynamics defect or a stance residual, which another iteration contracts.

~~An extra iteration runs only if t_elapsed + t_iteration ≤ `adaptive_budget_us`~~ (D-052; replaced by D-053, below). The gate (D-041) is unchanged, and each extra iterate is judged again.

**End-to-end deadline (D-053).** Let t_r be the request's stamp (monotonic clock, taken by the control thread when it copies the state and the planner), Δ the deadline (`adaptive_deadline_us`, the policy delay), m the scheduling and hand-over margin (`adaptive_margin_us`: the control thread collects outputs only at its 2 ms ticks). An extra iteration starts only if

  (now − t_r) + c · T̂_it + T_gate + T_copy + m ≤ Δ,

with T̂_it = max(this request's measured iteration, 0.98 · T̂_it of the previous request, every measured extra iteration) (a slowly decaying maximum, so the larger cost of iterations at contact transitions is remembered), c = `adaptive_cost_factor` (1.25), T_gate this request's gate time and T_copy ≈ 50 µs. The elapsed time includes the measured state, the warm-start shift, the configuration, the queueing on the worker and the first iteration, all of which D-052's budget missed. An iteration that turns out more expensive than predicted cannot be interrupted: its output is then late, which the control thread classifies (below).

**Certified candidate.** If the plan before an extra iteration passed the gate (the transition trigger), it is kept; if the extra iteration ends in a QP failure or a gate rejection, the kept plan is published (same request: same measured state, references and contact schedule) and the warm start continues from it.

**Arrival classes** (control thread, controller time; `mpc::classifyArrival`). A certified output for t₀ is due at t₀ + T_d (T_d = `policy_delay`). Received by then: on time (activated at t₀ + T_d). Received within a further `max_policy_lateness` L: late, activated on receipt (it is fresher than the policy it replaces). Received later: expired, never activated. Uncertified: rejected. Default L = policy validity − T_d (80 ms): a late policy is used while it can still be sampled. A first choice, L = 10 ms (age within the 30 ms D-036 validated), was measured to be worse under sustained overload, where discarding policies left only the weaker planner-reference recovery (D-053 addendum).

## 10. Pinocchio ↔ MuJoCo state and dynamics conventions (`sim::StateMap`)
**Coordinates.**

| | configuration | velocity |
|---|---|---|
| Pinocchio | q = [p; quat (x, y, z, w); q_j] | v = [v_B; ω_B; q̇_j], base LOCAL: v_B = Rᵀ ṗ |
| MuJoCo (free root) | qpos = [p; quat (w, x, y, z); joints] | qvel = [v_W; ω_B; joints]: world linear velocity of the body origin, body-frame angular velocity |

Joints are matched by name. The order happens to be identical for the G1 (the test asserts the mapping, not the order).

**Velocity map.** qvel = T(q) v, with T = blkdiag(R, I₃, P), where R is the base rotation and P the joint permutation. T is orthogonal.

**Consequences**, used in the agreement test and needed again in the simulation runtime:
- **Generalized forces.** The power is the same in both coordinates (τ_mjᵀ qvel = τ_pinᵀ v), so τ_pin = Tᵀ τ_mj.
- **Mass matrix.** Kinetic energy ½ qvelᵀ M_mj qvel = ½ vᵀ M_pin v gives M_pin = Tᵀ M_mj T.
- **Bias forces.**
  - Differentiating qvel = T v gives q̈vel = T v̇ + Ṫ v, with Ṫ v = [Ṙ v_B; 0; 0] = [R (ω_B × v_B); 0; 0].
  - Substituting into M_mj q̈vel + c_mj = τ_mj and projecting with Tᵀ gives b_pin = Tᵀ (c_mj + M_mj Ṫ v).
  - Without the Ṫ term the bias forces disagree by 64 % (relative) at nonzero base velocity, as a negative control in the test showed.
- **Forward dynamics.** v̇ = Tᵀ (q̈vel − Ṫ v).

**Centroidal momentum.** MuJoCo's `subtree_linvel` and `subtree_angmom` of the root body, filled only by `mj_subtreeVel`, give m v_G and L_G in world axes. They compare directly with Pinocchio's h_G = [m v_G; L_G].

## 10a. Integrating the centroidal dynamics over a stage: what is exact (D-066)
Over a stage the inputs are held: contact forces f_i and sole torques τ_i (world axes) and joint velocities v_j. With F = Σ f_i, a = g + F/m, T the stage length and index 0 the stage's start:

**Exact in closed form**
- v_c(t) = v_c0 + a t (CoM velocity, the linear part of h̄) and c(t) = c_0 + v_c0 t + a t²/2;
- q_j(t) = q_j0 + v_j t;
- the angular part ℓ = L/m, **if the loaded soles stand still during the stage** (p_i(t) = p_i0, which the stance rows ask for; a swinging foot carries no force). Inserting c(t) into mℓ̇ = Σ [(p_i − c) × f_i + τ_i] and using a × F = −m a × g:

  ℓ(t) = ℓ_0 + (t/m) Σ [(p_i0 − c_0) × f_i + τ_i] − (t²/2m) v_c0 × F + (t³/6) a × g.

- the base position, from the CoM: p(t) = c(t) − R(t) r(q_j(t)), with r(q_j) the CoM in the base frame (a function of the joints alone).

**Numerical:** only the base rotation. The angular momentum about the CoM in base axes is Rᵀ m ℓ = I_c(q_j) ω + H_c(q_j) v_j, where I_c and H_c are the angular rows of the centroidal map at the identity base pose. Hence a linear-in-ω, time-varying equation on SO(3):

  Ṙ = R [ω]ₓ,  ω(t, R) = I_c(q_j(t))⁻¹ (Rᵀ m ℓ(t) − H_c(q_j(t)) v_j),

in which ℓ(t) and q_j(t) are known in advance.

**Methods compared** (all give a map x_1 = Φ(x_0, u) on R⁶ × SE(3) × R²³):
1. *Euler* (the OCP's): h̄_1 = h̄_0 + T ḣ̄_0, q_1 = q_0 ⊕ T v(x_0, u).
2. *Midpoint*: the same vector field at x_0 ⊕ (T/2) f(x_0, u) (second order; a second evaluation of everything).
3. *Analytic*: the closed forms above, the rotation by one Euler step R_1 = R_0 Exp(T ω_0).
4. *Hybrid*: the closed forms, the rotation by the Lie-group midpoint rule: ω_0 = ω(0, R_0), R_m = R_0 Exp((T/2) ω_0), ω_m = ω(T/2, R_m) with ℓ(T/2) and q_j(T/2) exact, R_1 = R_0 Exp(T ω_m). One extra evaluation of I_c and H_c, none of the contact terms.

**Derivatives of the hybrid step** (tangent vectors LOCAL; δθ_0 the base rotation; J_r the right Jacobian of SO(3)). With δc_0 = J_com δq and δp_i0 = J_i δq:
- δℓ(t) = δℓ_0 + (t/m) Σ [(δp_i0 − δc_0) × f_i + (p_i0 − c_0) × δf_i + δτ_i] − (t²/2m)(δv_c0 × F + v_c0 × δF) + (t³/6m) δF × g;
- δθ_m = Exp((T/2)ω_0)ᵀ δθ_0 + (T/2) J_r((T/2)ω_0) δω_0, with δω_0 the angular rows of the OCP's ∂v/∂(x, u);
- δω_m = I_cm⁻¹ [m R_mᵀ δℓ_m + (m R_mᵀ ℓ_m) × δθ_m − H_cm δv_j − D_m (δq_j + (T/2) δv_j)], D_m = ∂(I_c ω_m + H_c v_j)/∂q_j at fixed ω_m, v_j (the joint columns of Pinocchio's centroidal-momentum derivative at the identity base pose);
- δθ_1 = Exp(Tω_m)ᵀ δθ_0 + T J_r(Tω_m) δω_m;
- R_1ᵀ δp_1 = R_1ᵀ (J_com δq + T δv_c0 + (T²/2m) δF) + r_1 × δθ_1 − (∂r/∂q_j)_1 (δq_j + T δv_j).

**When the closed form is exact** (tests `CentroidalStep.*`, against the independent integrator):
- *If and only if each contact wrench is constant about a point fixed in the world.* The foot may move and rotate meanwhile: a foot rolling about its centre of pressure under a constant ground reaction is covered. A sole standing still is the special case in which "about the sole reference point" means the same.
- If instead the wrench is held in world axes about the *moving* sole point (the OCP's Euler and midpoint steps read the inputs so), the angular momentum differs by at most (T²/2m) Σ |ṗ_i| |f_i| to leading order.
- If it is held in the sole's own axes, force and torque turn with the foot: the CoM velocity then differs by at most (T²/2m) Σ |ω_i| |f_i|, and ℓ by a further (T²/2m) Σ |ω_i| (|p_i − c| |f_i| + |τ_i|).
- The choice of reference point or of fixed axes for the same wrench does not matter (invariance to 1e-13).
- *Contact switches:* the closed forms are a flow, so constant-input pieces compose and a switch at a stage boundary costs nothing. A switch inside a stage is exact only if the stage is split there. The MPC gives each stage one mode, the one at its midpoint (sampled 1 µs after it, D-071: contact changes lie on the 2 ms grid of the control ticks and every tenth one falls exactly on a midpoint, where round-off decided the stage differently from one plan to the next); a force f is then on for up to T/2 too long or too short, a CoM velocity error of up to (T/2) |f|/m: about 50 mm/s for half the weight at T = 20 ms. This exceeds every integrator difference and is not addressed by any of them.

**What this does not change:** with v_j held, no integrator keeps a stance sole exactly still over a stage; the sole's drift at the end of a stage is a property of the input parametrization and the velocity-level stance rows. It is measured, not assumed, in D-066.

## 11. Whole-body controller: weighted and strict hierarchical (`humanoid_wbc`)
**Decision vector.** z = [a; λ; τ] ∈ R^{n_v + Σ n_λ,i + n_j}.
- a = v̇ ∈ R²⁹ is the generalized acceleration in Pinocchio's convention: base LOCAL [v̇_B; ω̇_B], then joints.
- λ_i is the wrench of each **active** contact i. For a 6D surface contact it is [f; τ] in world axes, about the contact frame's reference point. This matches the MPC input. Point contacts carry [f].
- τ ∈ R²³ is the actuated joint torque.

Inactive contacts have no λ_i, so their wrench is zero by construction.

### Hard constraints (identical at every level and in both modes)
1. **Rigid-body dynamics** (n_v rows): M(q) a + b(q, v) − Sᵀ τ − Σ_i J_iᵀ λ_i = 0.
   - J_i is the contact frame's Jacobian in LOCAL_WORLD_ALIGNED: [linear; angular] rows, matching λ_i in world axes.
   - M includes the joint armature (D-025).
2. **Contact acceleration consistency** (rows per contact): J_i a + J̇_i v = −K_d J_i v − K_p e_i.
   - J̇_i v is the classical frame acceleration at a = 0.
   - e_i is the pose error of the contact frame from its anchor: position in world, orientation log₃(R_Aᵀ R) mapped to world.
   - The stabilization (Baumgarte) terms correct drift. They are part of the hard constraint, not a task.
3. **Contact wrench feasibility.** U_i blkdiag(R_iᵀ, R_iᵀ) λ_i ≤ 0, using the 16-row cone (§9: inscribed friction pyramid, CoP rectangle, torsion) in the contact frame's axes. A point contact uses the 4-row friction pyramid plus unilaterality.
4. **Torque limits.** −τ_max ≤ τ ≤ τ_max (URDF effort). This bounds the total motor torque, because the command is pure feed-forward torque (kp = kd = 0 at first).
5. **Joint viability** (a simplified discrete-time version of Del Prete et al. 2018, stated as such), for each joint with period Δ and look-ahead Δ_q:
   - velocity: (−v_max − v)/Δ ≤ a ≤ (v_max − v)/Δ;
   - position: 2(q_min − q − v Δ_q)/Δ_q² ≤ a ≤ 2(q_max − q − v Δ_q)/Δ_q²;
   - acceleration capability: |a| ≤ a_max.

   **Outside the viable set** (the position bound contradicts the velocity/capability interval [lo, hi]), no acceleration within the capability stops the joint before its limit within Δ_q. The velocity and capability bounds stay hard, and the joint may not accelerate toward the violated limit: a ∈ [lo, min(hi, 0)] for the upper limit and [max(lo, 0), hi] for the lower one, clipped to [lo, hi]. *Justification:* the overshoot beyond the limit is monotone in the acceleration toward it, so any such acceleration increases it, while every braking acceleration within the capability reduces it. If |v| exceeds v_max by more than a_max Δ (the velocity interval itself is empty), the joint brakes at full capability. Each such joint is counted (`viability_conflicts`) and reported to the safety supervisor, which escalates after `max_viability_conflict` consecutive ticks (25 = Δ_q/Δ, the horizon within which effective braking restores viability; D-039). *(Before D-039 the whole velocity interval was kept, which allowed accelerating toward the limit.)*

**Certification** (every tick, `WholeBodyController::verify`, physical units, independent of the solver's report). ok requires all of:
- finite a, τ and wrenches;
- the dynamics residual;
- the contact acceleration residual;
- the cone rows;
- |τ| ≤ τ_max;
- the joint-viability acceleration bounds actually imposed this tick.

Every comparison is written as "not within tolerance", so a NaN fails it. *(Before D-039 a NaN output passed: x > tol is false for NaN, and max(0, NaN) = 0; reproduced with a backend that reports success with NaN.)*

### Tasks
Each task j is a linear residual r_j(z) = A_j z − b_j with a weight W_j ⪰ 0 (scalar, diagonal or full). Tasks never touch the QP backend.
- **Frame motion** (any frame: foot, hand, torso, base): J a + J̇ v = a*, with a* = a_ref + K_p e + K_d (v_ref − J v). Position and orientation are separate tasks.
- **Centre of mass:** J_c a + J̇_c v = c̈*.
- **Centroidal momentum rate:** A_G a + Ȧ_G v = ḣ*. Here A_G is the centroidal momentum matrix and Ȧ_G v comes from `computeCentroidalMomentumTimeVariation` at a = 0.
- **Joint posture:** S_j a = q̈_ref + K_p (q_ref − q) + K_d (q̇_ref − q̇).
- **Contact wrench tracking:** λ_i = λ_ref,i.
- **Torque and acceleration regularization:** τ = τ_ref, a = 0.

### Joint-limit recovery task (D-051; soft, off by default)
Per actuated joint j: d = distance to the nearer limit (negative beyond it), v_out = velocity toward it, s = ±1 its direction.
- **Beyond** (d < 0): a*_out = −k_p(−d) − k_d v_out, a PD back into the range that also brakes the outward velocity.
- **Inside, outward, within stopping distance** (v_out > 0, v_out²/(2a_b) ≥ d): a*_out = −v_out²/(2d), the constant deceleration that stops exactly at the limit. This accounts for the stopping distance, not only the sign of the acceleration.
- **Otherwise:** row weight 0.
- Row: a_j = s·max(a*_out, −a_max), with weight w only on rows that need it and never on a leg in the contact set. Recovering a stance ankle through a fixed foot moves the whole body (measured: it fought balance).
- **Hard rows unchanged:** the full rigid-body dynamics, contacts, cones, torque limits, and the viability row "no further outward acceleration" for a nonviable joint (§11, hard inequalities). So the task can never make the QP infeasible. A hard brake-to-rest row (a ≤ −v/h) could, and was removed.

### Equality elimination (shared by both modes)
Stack the hard equalities as E z = e. A rank-revealing QR of Eᵀ (column pivoting, relative tolerance) gives:
- a particular solution z̄ (minimum norm);
- an orthonormal basis N of null(E).

If ‖E z̄ − e‖ exceeds the consistency tolerance, the contact and dynamics constraints are **inconsistent**. The controller then reports it and does not publish (§ recovery). Every z = z̄ + N y satisfies the equalities exactly, up to rounding. The inequalities become (C N) y ≤ d − C z̄.

### Strict hierarchy (lexicographic weighted least squares)
Levels 1..p. For level k, with z = z̄_{k−1} + N_{k−1} y:

  minimize over y:  ½ Σ_{j ∈ level k} ‖W_j^{1/2} (A_j (z̄_{k−1} + N_{k−1} y) − b_j)‖² + ½ ε ‖Zᵀ y‖²
  subject to       (C N_{k−1}) y ≤ d − C z̄_{k−1},

with X = B_k N_{k−1} and Z an orthonormal basis of null(X): only the directions this level does not determine are regularized.

**Preservation.** Let y* be the solution. Then z̄_k = z̄_{k−1} + N_{k−1} y* and B_k = [W_j^{1/2} A_j]_{j ∈ k} N_{k−1}, and N_k = N_{k−1} null(B_k), computed by rank-revealing QR.
- Every later level searches only z̄_k + N_k y′. On that set B_k y is constant, so each higher-priority task's weighted residual vector is exactly preserved: **preservation of the achieved value is exact.**
- **Optimality of the achieved value is exact only for an exact level optimum y*.** The minimizer set of a strictly convex least-squares objective over a convex feasible set has a unique image W^{1/2} A z, so the constraint W^{1/2} A z = W^{1/2} A z* describes the whole optimal set. The regularized level optimum y_ε is such a y* only when no active inequality couples range(Xᵀ) to Z (then Zᵀ y_ε = 0). Otherwise y_ε is biased, and the hierarchy preserves the biased value: a lower level cannot repair it. See "Regularization bias" below. *(Correction, review of 94a2b95: this section previously claimed exact lexicographic optimality without that condition, and an O(ε) bias; the bias in the task residual is O(√ε).)*
- **Rank deficiency:** rank(B_k) < rows. Only the independent directions are removed, so redundant or rank-deficient tasks need no special case.
- **Infeasible lower levels:** a task that cannot be met simply keeps a residual. Higher levels are unaffected.
- **Inequalities:** they stay in every level's QP, so lower levels can never buy their objective with a hard-constraint violation.
- **Regularization:** see "Regularization bias" below. The value *achieved* at each level is what is preserved, so ε never breaks preservation; it can make a level's achieved value suboptimal. A final regularization task (torque, posture) makes the final z unique.

**Weighted mode.** The same computation with every task in one level (p = 1).

**Classifying a first-level failure** (D-031). An interior-point method without infeasibility detection reports the same status (iteration cap or minimum step) whether the hard set is infeasible or the solve stalled numerically. On every first-level failure the solver therefore solves a phase-1 problem over the equality null space:

  min over (y, t) of t + (δ/2)‖(y, t)‖²  subject to  l_i − t‖C_i N‖ ≤ C_i(z̄ + N y) ≤ u_i + t‖C_i N‖,  t ≥ 0,  with δ = 1e-10.

- **What t\* means.** The rows are normalized, so t* is the smallest uniform distance (in the scaled variables) by which any z satisfying the hard equalities must violate the hard inequalities. The phase-1 problem is always feasible.
- **Verdict.** t* > 1e-6 proves the hard set infeasible, and the most violated row names the group (cone, torque or viability). Otherwise the failure was numerical.
- **The proximal term** changes t* by O(δ‖y*‖²), far below the threshold.

**Recovery when the hard set is infeasible or inconsistent** (for example a contact-mode change against the plant state, or torque limits against the stabilization):
1. The tick is reported with the reason. Nothing is silently relaxed.
2. *Planned, not implemented (D-030):* retry once with contact acceleration consistency demoted to the highest-priority *task* level, wrench and torque constraints still hard, labelled degraded.
3. *Implemented now:* the last valid torque is reused for at most 5 ticks (10 ms), then a joint PD hold takes over. Both are counted in the telemetry. The safety layer's bounded fallback (§ safety) will replace this.

**Regularization bias** (D-030; quantified and corrected in D-039). The level QP uses ½ε‖Zᵀy‖² on the directions the level leaves free, ε = 1e-7 in the scaled variables (smaller values stall HPIPM next to active friction rows, D-030). Let f(y) = ½‖Xy + r‖², F the level's feasible set, y* an exact minimizer of f over F, and y_ε the regularized minimizer.
- *Cost gap.* y* is feasible for the regularized problem, so f(y_ε) + ½ε‖Zᵀy_ε‖² ≤ f(y*) + ½ε‖Zᵀy*‖², hence f(y_ε) − f* ≤ ½ε‖Zᵀy*‖²: O(ε).
- *Task-residual bias.* By first-order optimality of y* over the convex F, f(y_ε) − f* ≥ ½‖X(y_ε − y*)‖². Together: **‖X(y_ε − y*)‖ ≤ √ε ‖Zᵀy*‖**, i.e. O(√ε), scaled by how far an active inequality forces the free directions. It is not uniformly small: for the hard row z₀ ≤ δ z₁ (z₁ free) and the task z₀ = r with weight w, y_ε gives z₀ = r wδ²/(wδ² + ε), a bias r ε/(wδ² + ε): 9 % at w = 1, δ = 1e-3, ε = 1e-7 (test `RegularizationBiasesALevelWhen…`).
- *No bias without coupling.* If no active inequality couples range(Xᵀ) and Z, then Zᵀy_ε = 0 and y_ε = y*. The measured indicator is ‖Zᵀy_ε‖ (`LevelInfo::free_motion`); the regularization's share of the level's stationarity is ε‖Zᵀy_ε‖ (`reg_stationarity`).
- *Weighted mode.* Z = null of all stacked tasks. With the G1 task set (posture and torque regularization tasks included) Z is empty, so the weighted WBC carries **no** regularization and no bias (measured: 0 coupled ticks in every demo).

**Correction: proximal-point refinement** (`LexSettings::refine_max_iter`, `refine_tol`). Re-solve the level with the regularization re-centred at the current iterate:

  y_{j+1} = argmin_{y ∈ F} f(y) + ½ε‖Zᵀ(y − y_j)‖²  (same Hessian; g_j = Xᵀr − εZZᵀy_j).

Write y = (u, w) with w = Zᵀy; f depends on u only. With the value function φ(w) = min_u { f(u) : (u, w) ∈ F } (convex, because F is convex and f is convex), the iteration is exactly w_{j+1} = prox_{φ/ε}(w_j): the proximal-point method on φ (Rockafellar 1976). It converges to a minimizer of φ, whose min equals f*, so X y_j → X y* and the level becomes exact. For a polyhedral F and quadratic f, φ is piecewise linear-quadratic and the convergence is linear (Luque 1984); in the example above each step contracts the bias by ε/(wδ² + ε).
- *Stopping.* y_{j+1} satisfies the **unregularized** level's KKT conditions except for the stationarity term ε‖Zᵀ(y_{j+1} − y_j)‖. Iterate until that is ≤ refine_tol (default: the level QP's own tolerance).
- *Noise floor.* The level QP resolves the ε-curvature directions only to about tol/ε. Below that the steps stop contracting and merely random-walk the free directions, so a step that does not halve the stationarity term ends the iteration. Measured: the 9 % bias is removed to ≤ 5e-6 in 3–6 steps; random problems at ε = 1e-7 go from 1.1e-4 to 3.5e-7 relative error (test).
- *Default: off for the G1* (`wbc.refine_max_iter = 0`). Measured on the hierarchical demos (D-039): the one-shot bias is ≤ 6.5e-3 m/s² on the CoM acceleration, ≤ 1.2e-2 rad/s² on the pelvis orientation and ≤ 0.4 N on the unload wrench. That is negligible against the tracking errors, and capping at 2 refinements costs up to +90 % WBC P99. It is available for experiments where exact lexicographic optimality matters.

**Torque continuity options (D-054; all off by default).** Three ways of choosing among a level's optimal points, or of adding continuity, were implemented and measured (BENCHMARKS "WBC torque continuity"). None changes a hard row.
- *Centred regularization* (`wbc.continuity`): ½ε‖Zᵀ(y − y_c)‖² with y_c = Nᵀ(z_prev − z̄), the previous certified solution projected on the level's search set (N has orthonormal columns). Points of a level's preserved set achieve the same rows B_k z, so later levels are independent of this choice; it matters only through the regularization bias (it biases toward z_prev instead of toward z̄) and for directions no level determines. Test `Lexicographic.RegularizationCentreMovesOnlyUndeterminedDirections`.
- *Torque continuity task* (`task.torque_rate`): τ = τ_prev at a chosen level (lowest: it can use only what every level above leaves free).
- *Contact-wrench continuity task* (`task.wrench_rate`): λ_i = λ_i,prev for each active contact (a newly active contact starts from zero).
- **Observed** (stepping demo, strict hierarchy, HPIPM level QPs). The large torque rates (P99 ≈ 10 kN·m/s, against 0.2 kN·m/s weighted) do not come with rank changes of any level's null space (the free dimensions stay 7/6/0) or with torque saturation (1 saturated tick in 15 000), and centring the regularization does not reduce them. They cluster in double-support weight shifting. At one such cluster the commanded normal force of the lightly loaded foot drops onto f_z = 0 in a tick where the top level (CoM, pelvis orientation) is still achieved to 2e-8; in the following ticks the top level is no longer achievable (residual up to 2), and the force returns after 14 ms.
- **Hypothesis, not established.** The internal force distribution is decided by the lowest level; its choice changes the motion, and on the next ticks a hard row (a cone row of that foot, presumably) makes the top level infeasible, a cycle across ticks. Not excluded: a numerical non-optimum of the level QPs (ε = 1e-5 instead of 1e-7 lowered P99 by about 20 %), and the identity of the limiting hard row was not logged. A cross-check with ProxQP level QPs was not possible: in this configuration they fail (337 failures, 4053 degraded ticks in 30 s).
- Continuity at the lowest level did not reduce the rates, and adding it made stepping fall (wrench continuity at every weight tried; torque continuity at 1e-3). If the hypothesis holds, a remedy is a design change of the hierarchy (a load-distribution objective above posture), which changes the priorities and is left to the owner (D-054).

### Orientation sensitivity: where a base-pose error enters (D-058)
**Coordinates.** a = v̇ with the base part LOCAL (body axes). Let the base pose be X = (R, p) and let the estimate be X̂ = (E R, c + E (p − c)): a world rotation E = exp(θ) about a pivot c. A foot-anchored estimator keeps the estimated stance sole on its anchor, so c is the stance sole (measured for the EKF: base-position error / tilt error = 0.65–0.85 m/rad). Joint measurements and the LOCAL velocity do not change (leg odometry is a body-frame measurement).

**Proposition (equivariance).** M(q_j), the Coriolis forces C(q_j, v)v and every Jacobian in body or contact axes are functions of the joints and the LOCAL velocity alone. Writing the wrenches in contact axes, the cones, the dynamics rows' coefficients, torque limits and viability are too. Therefore X enters the WBC problem only through
1. the gravity force, M-row right-hand side g(q) = −[m Rᵀg_W; …];
2. the anchor feedback of the (hard) contact rows, k_p (X_anchor ⊖ X_foot);
3. the references and feedback of tasks stated in world axes: CoM, pelvis orientation, angular momentum, swing foot;
4. the world-axes wrench references.

All of these are in the right-hand side (e, r): after a rotation of rows the QP matrices (H, E, C) do not depend on X. Test `WbcOrientation.TheBasePoseEntersOnlyThroughGravityReferencesAndAnchors` takes exactly these eight terms from another pose and recovers that pose's solution; each term alone changes the torque.

**Parametric QP.** With only (g = Bᵀr, e) varying, the solution is continuous and piecewise affine in θ: while the active set 𝒜 stays the same,

  [H Eᵀ C_𝒜ᵀ; E 0 0; C_𝒜 0 0] [dz; dν; dμ] = [dg; de; 0]   (`fixedActiveSetSensitivity`),

and the slope changes where 𝒜 changes. Test `WbcOrientation.FixedActiveSetSensitivityMatchesFiniteDifferences`.

**Leading term.** A tilt error about the stance sole displaces the estimated CoM by θ × (c_com − c), horizontally h θ for a CoM at height h above the sole. The CoM task turns it into an acceleration error k_p h θ (k_p = 100 s⁻², h ≈ 0.6 m: ≈ 60 θ m/s² per rad when it is not compromised by other tasks). A LOCAL velocity error δv gives k_d δv (k_d = 20 s⁻¹). With the LIP relation between horizontal CoM acceleration and centre of pressure, the requested shift of the centre of pressure is

  Δp_cop = −(h/g) Δc̈ = (h/g) (k_p h θ + k_d δv).

Constant errors are cancelled by a reference c_ref taken from the same estimate; what remains is the change of the error between the state a plan was computed from and the state the WBC uses.


## 12. State estimation: contact-aided linear Kalman filter (`humanoid_estimation`, M5)
**Sensors** (G1: no foot force sensors, D-030):
- joint encoders q_j, q̇_j;
- the pelvis IMU `imu_in_pelvis` at r_imu = (0.04525, 0, −0.08339) m in `pelvis`, with no rotation (URDF). It provides:
  - orientation quaternion (w, x, y, z) of the IMU frame in W;
  - gyro ω_imu in the IMU frame;
  - accelerometer specific force f_imu = R_imuᵀ(a_imu − g) in the IMU frame.
- Contact comes from the controller's contact set (planned contacts plus kinematic touchdown).

**Base orientation and rate** are not estimated; they are rotated from the IMU by its fixed mounting rotation R_bi:
- R_b = R_imu R_biᵀ;
- ω_b = R_bi ω_imu.

**State.** x = (p_b, v_b, p_L, p_R) ∈ R¹², all in W.

**Prediction over dt** (MuJoCo accelerometer convention checked in the test: at rest it reads +g along the vertical):
- The IMU-point acceleration is a_imu = a_b + ω̇_b × r + ω_b × (ω_b × r), with r = R_b r_imu.
- The ω̇ × r term is neglected (ω̇ is not measured) and absorbed in the process noise.
- So a_b = R_b (f_b − ω_b × (ω_b × r_imu)) + g, with f_b = R_bi f_imu.
- p_b ← p_b + dt v_b + ½ dt² a_b, v_b ← v_b + dt a_b, p_i ← p_i.
- P ← A P Aᵀ + Q, with Q from the acceleration noise and a random walk on the feet (small in stance, large in swing).

**Measurements of a stance foot i.** fk_i(q_j) and J_i(q_j) are the sole position and joint Jacobian with the base at identity (Pinocchio, base frame).
- **Kinematics:** p_i − p_b = R_b fk_i.
- **Foot at rest:** 0 = v_b + R_b (ω_b × fk_i + J_i q̇_j), so v_b = −R_b(ω_b × fk_i + J_i q̇_j).
- **Flat ground:** p_i,z = ground height (D-034). This makes the height observable. It is an assumption of the baseline, not of the interface.

**Update.**
- K = P Hᵀ S⁻¹, computed as K = (S⁻¹(H P))ᵀ with a Cholesky solve (no inverse).
- Joseph form for P.
- At most 14 measurement rows, held in fixed-capacity matrices (no heap allocation).

**Touchdown.** The foot's state restarts at p_b + R_b fk_i, with its cross-covariances zeroed, so its swing-phase estimate does not pull the base.

**Robustness** (review finding 6, D-040).
- *Time.* dt = t_k − t_{k−1} comes from the observations' own time stamps; the caller's clock is never used. The published state carries the time stamp of the last observation the filter **accepted**. The state's age is therefore visible downstream (safety checkpoint 2).
- *Input checks.* An observation with wrong sizes, NaN/Inf or a non-unit IMU quaternion is not used. So is one not newer than the last accepted, or one arriving more than `max_dt` (20 ms) after it. After such a gap the estimate is invalid until re-initialized: a prediction across an unobserved interval is not trusted.
- *Decompositions.* Every Cholesky factorization (per-foot gate and joint update) is checked. A failure skips the update (the prediction stands) and is counted.
- *Rollback.* A non-finite x or P after the update restores the pre-update values, and the observation is counted as rejected. A non-finite estimate is never published or kept.
- *Innovation gate, per stance foot.* With the foot's 7 rows r_f, H_f and R_f: NIS = r_fᵀ S_f⁻¹ r_f, where S_f = H_f P H_fᵀ + R_f. A foot block with NIS > χ²₇(0.999) = 24.32 is not used this tick. This catches a slipping foot, an encoder fault, or a contact the kinematics contradict. Each tick is gated afresh (no latching), and a gated foot is counted.
- *Contact confidence* c_i ∈ [0, 1], from the controller (no force sensing):
  - 0 off the contact set;
  - a linear ramp to 1 over 20 ms after an activation;
  - scaled by the remaining fraction of the unload window before a planned lift-off.

  R_i ← R_i / c_i; below c_min = 0.1 the foot is treated as swinging.
- *Validity:* initialized, finite, no gap, and every base-velocity standard deviation ≤ 0.5 m/s.

**Output (Pinocchio conventions).**
- q = (p_b, quaternion (x, y, z, w) of R_b, q_j).
- v = (R_bᵀ v_b, ω_b, q̇_j), i.e. LOCAL base velocity.

**Known limitations.**
- Yaw and horizontal position are unobservable: they come from the IMU orientation and drift with it.
- Contact confidence comes from the contact set and the schedule; there is no force sensing.
- Flat ground is assumed for the height measurement.
- The ω̇ × r term is neglected.
- The invariant EKF (PLAN §6.8) is deferred until these limitations are measured to matter.

## 13. Safety supervisor (`humanoid_safety`)
**Three checkpoints per tick** (review finding 3, D-040; `controllers::ControlLoop` is the one implementation of the order):
1. *Observation*, before the estimator: joint arrays of the model's size, finite values, |q_imu| within 1e-3 of 1, and the time stamp. The stamp may be at most `max_observation_age` (10 ms) old, not in the future, and not older than the previous tick's.
2. *State*, before Pinocchio, the planner, the MPC and the WBC: `valid`, sizes nq and nv, finite values, |q_base| within 1e-6 of 1, and the time stamp (at most `max_state_age` (10 ms) old and not in the future). For an estimate, the stamp is its last accepted observation's.
3. *Command*, before the motors: `apply()` repeats 1 and 2 (the verdict is the supervisor's), checks the controller's health, then the command:
   - sizes;
   - finite values;
   - PD gains in [0, kp_max] × [0, kd_max]. These are software sanity bounds (500 N·m/rad, 20 N·m·s/rad), not hardware values.

A tick that fails 1 or 2 runs no estimator update (for 1) and no controller (for 1 or 2). Failing either is an emergency (Damping, D-035). The controllers and the MPC also refuse an unusable state themselves (defense in depth).

**Total motor torque.** The motor law is τ_j = τ_ff,j + kp_j(q_des,j − q_j) + kd_j(q̇_des,j − q̇_j), evaluated by the driver on its own fresh measurements. The supervisor evaluates it on the measured state it received. If |τ_j| > τ_max,j it sets τ_ff,j ← clamp(τ_j, ±τ_max,j) − PD_j, so the total equals the clamped value exactly (at the supervisor's measurement).

**Rate limit.** |τ_ff,j(t) − τ_ff,j(t − T)| ≤ ρ T, with ρ = 5e4 N·m/s (D-035).

**Tilt.** θ = arccos(R_b,zz) from the controller's base orientation (Pinocchio quaternion order (x, y, z, w)).

**Modes.** Nominal and Degraded are recoverable per tick. Fallback (q_des = q at the transition, kp_hold, kd_hold, τ_ff = 0) and Damping (kp = 0, kd = kd_damp, q̇_des = 0, τ_ff = 0) are latched. Fallback is chosen only in double support; otherwise Damping.

**Observation faults: bridging and escalation** (D-050; owner decision: one invalid packet must not latch Damping).
- **Classification** of the packet received in a tick, against the newest accepted one (`assessObservation`, checkpoint 1):

  | class | condition | estimator |
  |---|---|---|
  | corrupt | sizes, NaN/Inf or IMU quaternion | not used |
  | future | time stamp ahead of the clock | not used |
  | repeated | same time stamp: no new packet, i.e. missing | not used |
  | out of order | older | not used |
  | fresh | newer and at most `max_observation_age` old | updates the estimator |
  | late | newer but older than that | updates the estimator |
- **Link state**, with g = now − (newest accepted measurement) and b the number of non-fresh ticks among the last `packet_window` (W):
  - fresh: Nominal path;
  - not fresh, g ≤ `max_observation_gap` (G) and b ≤ `max_bad_packets` (B): **bridged** (Degraded). The controller runs on the estimator's extrapolation to now, x̂(now) = f(x̂(t_m), u_held, now − t_m): the last accepted IMU sample held, joints advanced by their last velocities, covariance propagated over the interval and checked against the velocity bound. The filter itself is not changed.
  - g > G, or b > B (repeated or intermittent invalid packets: an unreliable link), even with a fresh packet: **lost**, kSensorLost. That is a hold-type fault: Fallback from double support, holding the newest valid joints, otherwise Damping.
- **Timestamps.** A state carries t (the time it refers to) and t_m (its newest measurement). Checkpoint 2 bounds both: t is at most `max_state_age` old, and t_m at most max(`max_state_age`, G).
- **Emergencies that stay immediate:** base tilt beyond `max_tilt`, an invalid state on a live link (estimator divergence), and joint-velocity and command faults as before.
- **Consequences of a lost link are not double counted.** While the link is lost, the state's invalidity is not an emergency: the link-loss response decides. In Fallback the joint hold does not use the state, so an estimator left invalid by the outage does not escalate the hold to Damping. Tilt still does.
- **Simulation candidates, not hardware values:** G = 10 ms (the watchdog), W = 250 ticks, B = 50 (20 %). With `bridge_observation_faults` false (the struct default), the pre-D-050 behaviour holds: any invalid or stale packet → Damping. The simulation configuration (`mpc.conf [safety]`) enables bridging.

**Joint-limit recovery** (D-051; `joint_limit_recovery`). A joint beyond its range by more than `position_margin` opens an episode at t₀. It is recoverable (Degraded, kJointRecovery) while all three hold:
- every command since t₀ is certified (the WBC's residual checks, `health.ok`);
- for t − t₀ ≥ T_b (0.1 s), the deepest joint's outward velocity v_out ≤ 0;
- t − t₀ ≤ T_r (0.5 s).

Otherwise the episode is the hold-type fault kJointPosition. The depth is deliberately not a criterion: past the URDF range the joint is held by a stop whose position and stiffness are unknown, and in MuJoCo it is a soft constraint.

**Joint-hold capturability** (D-052; `min_hold_dcm_inside`). A joint hold freezes the posture, so it can stand only if the DCM ξ = c + ċ/ω, with ω = √(g/z_c), is inside the support polygon S of the feet on the ground. Fallback needs ξ at least m (1 cm) inside the hull of both stance soles' CoP rectangles (WBC anchors); otherwise Damping. It is a necessary condition, not a sufficient one: a hold started in the unload before a lift-off had ξ inside and still collapsed after 3 s (D-052).

## 14. Gait references and the MPC–WBC policy (`humanoid_planning`, `humanoid_mpc`; D-032, D-033, D-036)
**LIP / DCM CoM reference.** The LIP is c̈ = ω²(c − p) for the horizontal CoM c and ZMP p, with ω = √(g/z_c), where z_c is the standing CoM height above the mean foothold height.
- **ZMP reference** (piecewise linear in gait time τ):
  - single support: the stance foot plus the standing CoM offset along the foot's heading;
  - double support: linear between consecutive supports;
  - before the first step and after the last previewed one: the feet midpoint plus the offset.
- **DCM.** ξ = c + ċ/ω satisfies ξ̇ = ω(ξ − p). On segment j, with p = p_a + b_j(τ − τ_a), the bounded solution is
  - ξ(τ) = p(τ) + b_j/ω + K_j e^{ω(τ − τ_b)},
  - with K_j = ξ(τ_b) − p(τ_b) − b_j/ω.
  - It is computed backward from ξ = p at the end of the preview. The truncation error decays as e^{−ω Δτ}.
- **CoM.** It satisfies ċ = ω(ξ − c). The particular solution c_p = p + (K_j/2) e^{ω(τ − τ_b)} (check: ċ_p = b + (ω K_j/2)e, and ω(ξ − c_p) = b + ω(K_j − K_j/2)e) gives
  - c(τ) = c_p(τ) + (c(τ_a) − c_p(τ_a)) e^{−ω(τ − τ_a)},
  - propagated forward from the reference's own anchor. ċ = ω(ξ − c) and c̈ = ω²(c − p).
- **Re-anchoring.** At each `update()` the anchor is re-set on the current plan, so c is continuous in time; ċ may jump when an accepted touchdown changes the plan.

**Input reference** (per stage, for the stage's contact mode). F = m(c̈_ref − g) acting through the ZMP reference.
- **Single support:** w = (F, (p − p_s) × F) at the stance sole point p_s. The torque places the foot's CoP at p.
- **Double support:** α = clamp(((p − p_r) · (p_l − p_r)) / ‖p_l − p_r‖², 0, 1) in the horizontal plane, then f_l = αF and f_r = (1 − α)F. The residual moment about p, (p_l − p)×f_l + (p_r − p)×f_r, is cancelled by equal sole torques.
- **Lift-off ceiling (hard input bound):** f_z ≤ m g · max(0, t_lo − t_k) / T_unload for a stance stage within T_unload of its foot's planned lift-off t_lo.
- **Stage contact modes** are taken at stage midpoints t_k + dt/2.

**Policy sampling.** Exact for the OCP's explicit Euler discretization.
- Stage k = ⌊(t − t0)/dt⌋, α = (t − t0)/dt − k.
- q(t) = q_k ⊕ α (q_{k+1} ⊖ q_k), using Pinocchio `interpolate`.
- v = (q_{k+1} ⊖ q_k)/dt.
- h̄(t) = (1 − α)h̄_k + α h̄_{k+1}, which is exact because h̄ is linear in time over a stage.
- Wrenches w_i = u_k (zero-order hold).
- CoM reference c(q(t)). ċ_ref = h̄_lin(t), which holds identically because A_G v = m h̄. c̈_ref = g + Σf_i/m.
- L̇_ref = Σ(p_i − c) × f_i + τ_i.
- The WBC uses h_ref = m h̄.
- **Validity.** Sampling outside [t0, valid_until] is refused.
- **Activation.** A policy computed from the state at t0 is activated at t0 + T. With T ≈ 0, the WBC position and velocity references coincide with the measured state at activation, and the closed loop diverged (D-036).

**Publication gate** (review finding 2, D-041; `plan_gate`). Every solved plan is judged, whatever the solver's status, and published only if the status is usable **and** the gate passes.
1. *Finite:* every x_k and u_k of the horizon.
2. *Initial state:* ‖x_0 ⊖ x_init‖_∞ ≤ 1e-6. A full SQP step satisfies the linearized initial-state row exactly, and the row is linear in the tangent space.
3. *Nonlinear dynamics defects* d_k = F(x_k, u_k) ⊖ x_{k+1} at every stage, per group. h̄_lin and q_j are linear in the explicit-Euler dynamics, so their defects are round-off; h̄_ang, the base position and the base orientation are nonlinear. The thresholds are physical. Each one bounds a rate-equivalent inconsistency of the references the WBC samples, and also caps the error accumulated over the five executed transitions at the MPC's own cost tolerance σ:

   | group | threshold | rate equivalent (d/dt) | 5 d vs σ |
   |---|---|---|---|
   | h̄_lin | 0.01 m/s | CoM velocity, ~1× the KF's RMS | 0.05 = σ_hlin |
   | h̄_ang | 1.0e-3 m²/s | moment m d/dt about the CoM = a CoP shift of d/(g dt) = 5.1 mm | 0.005 = σ_hang |
   | base position | 5e-4 m | 25 mm/s (~3× the KF's velocity RMS) | 2.5 mm ≪ σ_pos 10 mm |
   | base orientation | 1e-3 rad | 50 mrad/s | 5 mrad ≪ σ_ori 50 mrad |
   | joints | 1e-3 rad | 50 mrad/s | 5 mrad ≪ σ_joint 0.2 rad |

   *Where the defects come from.* They are the residual of one SQP iteration per tick (RTI). With 1, 2 and 3 iterations, the maximum h̄_ang defect of a 0.2 m/s walk is 1.2e-3, 5.0e-6 and 3.8e-7 m²/s; position and orientation behave alike. This is Newton's quadratic contraction, not a model error. They concentrate where the per-tick step is largest:
   - stage 0, which absorbs the jump to the new measurement;
   - the last stages, which absorb the newly previewed references and contact modes.

   A stage reaches the executed window after about 20 iterations. Hence:
   - stages 0 … K−1 (the ones the WBC can sample, K = ⌊validity/dt⌋ + 1 = 6) use the thresholds above;
   - later stages use 10× them. A defect at that bound is brought within the window threshold by one more iteration (measured contraction d⁺ ≈ C d², C ≈ 3.5–12 in these units). Anything larger means divergence or corruption.
4. *Physical constraints on stages 0 … K−1* (before D-041, a fixed 3 stages = 0.06 s of a 0.1 s policy):
   - wrench cone and friction;
   - swing wrench;
   - joint position and velocity limits;
   - the lift-off ceiling;
   - the stabilized stance rows: at the measured state for stage 0, and at the plan's own states for k ≥ 1 (a planned stance foot must not slide). Both use the same limits (0.01 m/s, 0.05 rad/s).

**Warm start after a rejection** (D-041). The iterate of every solve refers to its own t0. The next tick shifts it by the elapsed time in whole stages, n = round((t − t0)/dt): one stage when every period is solved, more after skipped requests. An iterate is re-seeded (constant state at the new measurement, reference inputs) in these cases:
- the solver failed;
- the plan was non-finite;
- the initial state was inconsistent;
- n is outside [0, N) or not close to a whole stage.

A plan rejected on a physical criterion (defect, constraint, stance row) is continued from instead, because one more iteration contracts its residual quadratically. Re-seeding after every rejection had cascaded: plans re-seeded from a constant-state guess with one iteration violated the stance rows of their later stages by 2–4 cm/s. That gave 7–11 consecutive rejections, a stale policy and a stopped walk in the validation runs.

**Recovery when policies are missing** (rejected, late or absent; D-041).
1. **While the active policy covers t** (validity 0.1 s): it is used.
2. **When it expires (stale):** the WBC follows the planner's own references: the LIP CoM with its velocity and acceleration, and the heading. These are dynamically consistent, unlike frozen policy references. After a grace of policy_delay + one MPC period (no plan can arrive sooner):
   - the controller stops stepping; the planner finishes the step in progress, then stands;
   - this is reported to the supervisor as `recovering` (Degraded), with its own bound max_recovery = 2.5 s: finishing a step takes t_swing + max_late, and coming to rest takes t_double plus three LIP time constants.
3. **Once the robot stands at rest** (no lift-off scheduled, both feet in contact, planned CoM stationary, CoM speed < 5 cm/s): a still missing policy is reported as stale, and the supervisor's joint hold follows after 100 ms (D-035).
4. **The gait stays stopped** until it is commanded again. A plan that becomes valid in the meantime is tracked as usual.

*Before D-041:* frozen references while the planner kept stepping. A 0.3 s outage while walking made the robot fall.

**Contact-mode mismatch** (review finding 4, D-043). Each tick, each foot's stance in the sampled policy is compared with the WBC contact set (no force sensing: planned contacts plus kinematic touchdown).
- **Type A: the policy expects a contact the WBC lacks** (late touchdown, a lost contact). The policy's CoM-acceleration and angular-momentum-rate feed-forward assume that support, so they are dropped for the tick; position and velocity references are kept. Bound: the planner's late-touchdown limit plus one policy delay (`max_late` + 0.02 = 0.32 s); the planner itself stops stepping at `max_late`.
- **Type B: the policy has a foot in swing that the WBC has in contact** (early touchdown). That foot's policy wrench (zero) is not tracked. Bound: policy_delay + two MPC periods (60 ms); within that, the next plans include the touchdown.
- **Beyond its bound** the policy is refused and treated as stale: planner references, then the recovery (D-041).

**Lost contacts (kinematic).**
- *Detection:* in double support both soles stand on the same flat ground (D-034). A contact sole more than 1.5 cm above the other for two ticks has lifted. Relative sole heights need only the encoders and the base orientation (IMU), not the base position estimate.
- *Reaction:* the contact is deactivated, so no force is commanded through it. The planner still has the foot in stance, so the swing task pulls it back to its foothold, and the kinematic touchdown re-activates it there.
- *Reporting:* while re-establishing, the controller reports `recovering` (Degraded, bounded by max_recovery), so the plans it rejects meanwhile (they assume the contact) do not count as a missing-policy fault.
- *Limits:* a lifted stance foot is not observable this way in single support; the supervisor's tilt check is the backstop. Non-flat ground breaks the criterion, as it breaks the KF's height update.

**Recovery stepping** (review finding 10, D-044; standing only).
- *Capturability.* With the LIP, ξ = c + ċ/ω and ξ̇ = ω(ξ − p), where the CoP p is confined to the support polygon S. With p at the point of S closest to ξ, ξ(T) = p + (ξ − p)e^{ωT}. If ξ ∉ S, no CoP in S stops the divergence and a step is necessary.
- *Trigger:* the planner stands, both feet are in contact, and ξ is beyond S by more than `margin` (0.5 cm). S is the convex hull of both soles' CoP rectangles, the same rectangles the WBC enforces.
- *Foot:* the one on ξ's side of the feet midpoint (heading frame).
- *Foothold.* During the unload (`lift_delay`) and the swing (`t_swing`), the only ZMP is the stance foot. With the CoP at its point p_s closest to ξ, the new foot goes to ξ(T) = p_s + (ξ − p_s)e^{ωT}, T = lift_delay + t_swing, so that ξ is captured on it. It is kept at least `min_width` laterally from the stance foot (no crossing) and within `max_step` of where it is.
  - *Lifting a foot from centred standing is itself a divergence* toward the swing side of half the stance width. A first version used the two-foot polygon's ZMP and fell even unperturbed.
- *Execution:* the planner runs one step with the requested foothold and swing duration (`GaitPlanner::requestRecoveryStep`), then stands. The MPC re-plans with the new contact schedule; when its plans are rejected, the WBC runs on the planner's references (D-041).

**Standing re-anchor** (D-049). The estimate's horizontal position is unobservable (§12, §15) and drifts.
- *Why:* walking re-anchors each stance foot at its touchdown. Standing kept the anchors and footholds captured once, so the WBC's contact position hold and the MPC's stabilized stance rows held the estimated soles at points fixed in a drifting frame. The controller then moved the true CoM against the drift. Under a consistent drift (ground truth plus a ramp on position and velocity), standing fell at 3.8 mm/s (11 s) and 2 mm/s (19 s).
- *Rule:* while standing (Stand requested and in effect, no step or lift-off scheduled, no recovery step, both feet in the contact set), both anchors and both footholds move by the same displacement Δ each tick:
  - Δ = min(1, dt/τ) · ½ Σ_i (ŝ_i − A_i)_xy, rate-limited to |Δ| ≤ ρ dt;
  - τ = 1 s, ρ = 1 cm/s;
  - ŝ_i are the estimated soles and A_i the anchors.
  The planner's LIP anchor moves by Δ too. The LIP solution is translation-invariant, so the CoM reference translates with the feet without a transient.
- *Why the common mode only:* a drift of the estimate frame moves both estimated soles by the same translation, while a foot creeping on the ground moves one relative to the other. The contact position hold keeps resisting the differential motion. Per-foot re-anchoring accepted the feet's creep in MuJoCo's soft contact: they spread by 7 cm and yawed over 250 s, and the MPC's stance rows, still holding the feet's yaw, were rejected by the gate.
- *Bound:* under a drift v the references lag by vτ instead of accumulating. Common-mode creep (the whole robot sliding) is indistinguishable from drift and is accepted at ≤ ρ.

## 15. Bias-aware error-state EKF (`estimation::ErrorStateEkf`, D-048)
**Why** (D-047). The baseline KF (§12) copies the IMU's orientation and rate. Its foot-at-rest row v_b = −R(ω_m × fk + J q̇) then carries the gyro bias: the velocity estimate is biased by −R(b_g × fk), about 0.75 m × b_g. The base and the random-walk feet drift together, so the innovations stay small and the drift is invisible to the gate.

**State.** Nominal x = (R ∈ SO(3), v, p, d_L, d_R ∈ R³ in W, b_g, b_a ∈ R³ in base axes). The G1's IMU has no mounting rotation; a general R_bi rotates the IMU's samples into base axes first.

**Error state** δx ∈ R²¹ = (δθ, δv, δp, δd_L, δd_R, δb_g, δb_a), with R = R̂ Exp(δθ) (body-frame error) and additive errors elsewhere. Injection x̂ ← x̂ ⊕ δx. The reset Jacobian I − ½[δθ]× is neglected (|δθ| ≪ 1 per update).

**Propagation** with the IMU as input over dt (the observations' own time stamps):
- ω̂ = ω_m − b̂_g;
- f̂ = f_m − b̂_a − ω̂ × (ω̂ × r_imu). As in §12, ω̇ × r_imu is neglected and covered by the process noise.
- â = R̂ f̂ + g;
- p̂ ← p̂ + dt v̂ + ½dt² â, v̂ ← v̂ + dt â, R̂ ← R̂ Exp(dt ω̂). Feet and biases are constant.

**Error transition** Φ = I, except:
| block | value | note |
|---|---|---|
| Φ_θθ | Exp(dt ω̂)ᵀ | |
| Φ_θbg | −dt I | J_r(dt ω̂) ≈ I; error ½\|ω̂\|dt² |
| Φ_vθ | −dt R̂[f̂]× | |
| Φ_vba | −dt R̂ | |
| Φ_pv | dt I | |
| Φ_pθ | −½dt² R̂[f̂]× | |
| Φ_pba | −½dt² R̂ | |

The dependence of the centripetal term on b_g is neglected: at most |ω̂||r_imu| dt per unit bias.

**Process noise** (continuous densities × dt): σ_g² on δθ, σ_a² on δv, ¼dt²σ_a² on δp, σ_d² on a foot (stance: micro-slip; swing: large), σ_bg² and σ_ba² on the bias random walks.

Both Jacobians are checked against central finite differences on the manifold (`test_error_state_ekf`). The flat-sole rows below make the measurement Jacobian 9 × 21.

**Measurements of a stance foot i** (fk_i, R_fk,i, J_i: sole position, rotation and Jacobian in the base frame from the encoders):
| rows | measurement | model h(x) | Jacobian (non-zero blocks) |
|---|---|---|---|
| 3 | fk_i | Rᵀ(d_i − p) | θ: [Rᵀ(d_i − p)]×; p: −Rᵀ; d_i: Rᵀ |
| 3 | −J_i q̇ | Rᵀv + (ω_m − b_g) × fk_i | θ: [Rᵀv]×; v: Rᵀ; b_g: [fk_i]× |
| 1 | ground height | d_i,z | d_i,z: 1 |
| 2 | 0 | Sᵀ R_fk,iᵀ Rᵀ e_z, S = [e_x e_y] | θ: Sᵀ R_fk,iᵀ [R̂ᵀe_z]× |

The second block is the baseline's foot-at-rest row with the bias as a state: this is where b_g enters linearly. The last block says the stance sole is flat on flat ground (D-034; the WBC's stance contacts are flat 6D contacts).

**Update.**
- Per-foot gate: NIS on the foot's 9 rows against χ²₉(0.999) = 27.88.
- Noise scaled by 1/confidence; below c_min the foot swings.
- K = (S⁻¹(H P))ᵀ by Cholesky; Joseph form.
- Touchdown: d_i ← p̂ + R̂ fk_i, with the covariance this implies (J = [−R̂[fk_i]×, I] on (θ, p)), plus σ_kin².
- **The IMU quaternion's tilt is never used after reset** (R̂₀ with init_tilt_std, init_yaw_std): its constant offset is unobservable and, used as a white-noise measurement, would pass straight to the estimate.
- **Its heading is used** (default `imu_yaw_noise` = 0.01 rad, 1 row): r = wrap(ψ(R_imu) − ψ(R̂)), H_θ = e_zᵀR̂ (the world-z part of the body-frame error; small tilt). The baseline KF uses the IMU's heading too, and a constant heading offset is harmless: the heading reference is arbitrary.
  - *Why it is needed (measured, D-048):* without it the yaw-rate bias is weakly observable, through the base yawing against the feet. In single support, the foot-at-rest row confounds it with the base velocity through the foot's lateral lever arm (b_g,z × fk_i has a component ±0.1 m × b_g,z along x). Systematic contact-transition residuals then drove b̂_g,z to 0.01 rad/s (true 0), with a 0.08 rad heading error; 27 of 50 noise-only walks fell. With the heading row, or with b_g,z frozen, all 6 of the failing seeds tried walked.
  - *Caveat:* in this simulator the quaternion's heading is gyro-consistent by construction (D-047), so b_g,z is calibrated against it. On the G1 that depends on the vendor AHRS (magnetometer or not: unknown). The roll and pitch rate biases, which drive the D-047 failure, are estimated without the quaternion.
- Optionally (`imu_orientation_noise` > 0, experiments only), Log(R̂ᵀR_imu) is a 3-row measurement with H_θ = I.

**Observability** (what can and cannot be estimated from these sensors).
- *Never:* the horizontal position (2) and the yaw (1). Only the stance feet anchor them, and the feet are random-walk states. Every estimator of this class drifts in them. The controller must tolerate slow drift: D-047 shows that standing does not.
- *Tilt without the flat-sole rows.*
  - Gravity enters only through f_m. A body-frame tilt error δθ and a horizontal accelerometer bias produce the same specific-force residual δθ × Rᵀg while R is constant, so standing still they are not separable. Walking rotates the pelvis by only ±0.03 rad, so the separation is weak there too.
  - Two flat feet side by side (d_L,z = d_R,z = 0 with Rᵀ(d_L − d_R) measured) fix the roll about their connecting line. Nothing fixes the pitch.
  - Measured: after the initial drop the pitch error stayed at 0.009 rad, and a pitch-rate bias was 13 % estimated after 3 s standing.
- *With the flat-sole rows,* the tilt is referenced to the leg kinematics:
  - observable: roll and pitch, the roll and pitch rate biases, and then the horizontal accelerometer bias;
  - limit: the tilt error is bounded by the encoder offsets of the leg chain (hip pitch + knee + ankle pitch for pitch, ≈ σ_q√3), by sole compliance, and by the flatness of the ground;
  - measured: the roll- and pitch-rate biases estimated within 1 % after 3 s standing, tilt error 0.6 mrad.
- *Yaw-rate bias:* from the kinematics alone, observable only as the base yawing against fixed feet. It converges more slowly (64 % after 3 s standing) and is contaminated while walking (above). With the heading row it is calibrated against the IMU's heading.
- *Not observable:*
  - a constant IMU-quaternion offset, since the quaternion is not used;
  - joint encoder offsets, which shift the kinematic tilt reference and the foot positions;
  - the global heading.
  None of these is claimed.
- *Numerical check (D-055; the argument above was not computed before).* Local observability Gramian of the error state over a window from t₀, from the filter's own linearizations: W = Σ_k Ψ_kᵀ H_kᵀ R_k⁻¹ H_k Ψ_k, Ψ_k = Reset_k Φ_k Ψ_{k−1}, Ψ_{t₀} = I, where Reset_k is the touchdown re-initialization of a foot (d_i = p + R fk_i, rows J dx) and Φ_k the propagation; process noise is ignored (deterministic observability). It is scaled by prior standard deviations S (θ 0.02/0.02/0.01 rad, v, p, d 0.1 m(/s), b_g 0.01 rad/s, b_a 0.1 m/s²): an eigenvalue of S W S ≥ 1 means the window carries more information on that direction than the prior. Results, 1 s windows along closed-loop runs (`g1_mpc_sim --estimator ekf --ekf-observability 1`; test `ErrorStateEkf.StandingObservabilityLeavesOnlyHorizontalTranslation` on recorded standing data):
  | configuration | observable of 21 | unobservable or weak directions (scaled eigenvalue) |
  |---|---|---|
  | standing, flat-sole + heading rows (default) | 19 | horizontal translation of base and feet together (2; ~1e-9); third eigenvalue 43 |
  | standing, no heading row | 18 | + yaw (2e-6) |
  | standing, no flat-sole rows | 18 | + pitch tilt with the forward accelerometer bias (1e-3) |
  | walking 0.1 m/s, default | 16–19 | horizontal translation; the swinging foot's position (3) in windows that contain a swing |
  | walking, no flat-sole rows | 15–19 | + pitch tilt with the forward accelerometer bias (2.8e-2) |
  | walking, no heading row | 15–18 | + yaw (4.8e-2: walking yaws the base against the feet a little) |
  The yaw-rate bias is observable standing even without the heading row (through the foot-at-rest rows), as argued; it is the walking contamination (D-048) that the heading row removes. This is deterministic observability of the model as linearized by the filter; the unmodelled quantities in the list above (quaternion offset, encoder offsets) are outside the model and cannot appear in it.

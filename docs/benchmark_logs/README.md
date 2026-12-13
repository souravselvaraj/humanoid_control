# Raw benchmark logs

Unedited outputs. Interpretation and caveats are in `docs/BENCHMARKS.md`. All runs used the dev laptop (Intel Core Ultra 7 255H, CPU 2 pinned, `performance` governor, AC power) and a Release build.

| file | binary and arguments | code state |
|---|---|---|
| `m0_cpu_pcore2.txt` | `bench_m0_cpu 2` | `a9387b6` (M0) |
| `m0_gpu.txt` | `bench_m0_gpu` | `a9387b6` (M0) |
| `m1_ocp_qp_partial.txt` | `bench_m1_ocp_qp 2 15` | source identical to `e77e81e` except two warning casts. **Partial:** stopped after 21 of 56 rows to free the CPU for the profiling run |
| `m1_profile_full_e77e81e.txt` | `bench_m1_profile 2 100 AB` | `e77e81e` |
| `m1_profile_C.txt` | `bench_m1_profile 2 60 C` | `1e93f65` |
| `m1_pendulum_cases.txt` | `bench_m1_pendulum_cases 2` | `1e93f65` |
| `m1_mpc_pendulum.txt` | `bench_m1_mpc_pendulum 2` | `1e93f65` |
| `m1_profile_BP_c79d4da.txt` | `bench_m1_profile 2 100 BP` (B: Full QP strategy; P: O1 `ProjectEqualities`) | built from the working tree just before `c79d4da`. The bench source equals `c79d4da`; the solver path equals `6578f9f`. `sqp_solver.cpp` (adaptive-budget checks) and `KktChecker` (an optional, disabled scale) changed later; the effect on these timings is expected to be negligible but **was not re-measured** |
| `m1_scaling_c79d4da.txt` | `bench_m1_scaling 2 60` (parts R, F: seed-11 reproduction with the *original absolute* x0 perturbation, families, scaling, SPEED). The QP-level sources are unchanged from `c79d4da` to the final commit (`git diff` empty for `src/qp`, `equality_projection`, `qp_scaling`) | `c79d4da` |
| `m1_scaling_diagnosis_c4c3f89.txt` | `bench_m1_scaling 2 60 D` (seed-11 feasibility diagnosis with ProxQP verdict; cost-spread × `reg_prim` sweep with Hessian condition numbers) | `c4c3f89` |
| `m1_options_P_c4c3f89.txt` | `bench_m1_options 2 P` (closed-loop pendulum, O1/O2/O3, elastic-recovery prototype) | `c4c3f89` |
| `m1_options_SC_3803fd7.txt` | `bench_m1_options 2 SC 100` (synthetic, moving schedule; poorly conditioned cold) | `3803fd7` |
| `m1_options_P2_97fbf49.txt` | `bench_m1_options 2 P` (revised: gated O2, plan defects) | `97fbf49` |
| `m1_options_FC_97fbf49.txt` | `bench_m1_options 2 FC 100`: the F part (fixed schedule, converged start, timing breakdown). Its C part hung in the ProxQP verdict and was stopped | `97fbf49` |
| `m1_options_S2_97fbf49.txt` | `bench_m1_options 2 S 100 "35:25:d 35:50:d 35:25:s 35:50:s"` (moving schedule, converged start) | `97fbf49` |
| `m1_options_C2.txt` | `bench_m1_options 2 C` (poorly conditioned, status counts, ProxQP verdict off) | `97fbf49` + `g_proxqp_verdict` switch (next commit) |
| `m1_options_S_diagnosis_a1ad13a.txt` | `bench_m1_options 2 S 100 24:25:s` and `… 24:50:d` (ProxQP verdict on every O1 QP failure; O2 step lengths) | `a1ad13a` |
| `g1_standing_1b27294_gate_defect.txt` | `bench_g1_standing 2 CQPTE` (G1 standing comparison, first valid judge). **Its push and step tables are invalid:** the stance gate tested sole velocity instead of the stabilized stance-row residual (DECISIONS D-020 amendment 1). Kept as the record of that defect. Cold start, quiet standing (O1, O2) and parallel evaluation are unaffected | `1b27294` |
| `g1_standing_160735b.txt` | `bench_g1_standing 2 CDRQPTE`: cold start, diagnosis (ungated traces, capture points, ProxQP verdict, O3 at standing), push tick per iteration, closed loop (quiet, three pushes, step), parallel evaluation | `160735b` |
| `m4_wbc_final.txt` | the 7 demos with contact_kp 100 and settled anchors, hierarchical and weighted (HPIPM), plus `scripts/wbc_push_matrix.sh` | the M4-stepping commit |
| `m4_wbc_matrix.txt` | `g1_sim --controller wbc --demo D --mode M --backend B` for the 6 standing demos, hierarchical/weighted x hpipm/proxqp, plus weighted with `wbc_weighted.conf` (Release, ground-truth state) | the M4 commit |
| `m2_model_agreement.txt` | printed report of `test_model_agreement` (dev preset; Pinocchio vs MuJoCo at 1000 seeded states) | the commit that adds it (M2) |
| `g1_keep_a76e5a5.txt` | `bench_g1_standing 2 K`: the recoverable pushes under the "keep" rejection policy (iterate kept and shifted on a rejected tick; O2 `resetDuals()` at the first rejection) | `a76e5a5` |
| `g1_diag_push_trace_pre55c3881.txt` | per-tick trace of the converged O1 reference after the y push, plans applied ungated, **old sole-velocity gate**. Evidence for D-020 amendment 1, item 1 (2.75 mm drift → 27.5 mm/s "sole velocity" at stance residual 1e-16; drift 2.9 → 0.03 mm) | uncommitted working tree after `1b27294` (an early `diagnosePush`; superseded by part D in `55c3881`) |
| `g1_diag_pre_swing_cost_pre3e7d22f.txt` | part D before the swing-foot cost (capture points, O3 at standing, drift with 10 vs 1 substeps, x +0.6 ProxQP verdict; step: 43.06 mm / 430.6 mm/s at touchdown) | uncommitted working tree after `1b27294`, gate already on the stance residual, before `3e7d22f`. The per-tick foot positions of the step (126 mm / 0.30 rad during swing) were terminal output only and are not archived |

**Superseded runs, not included:**
- An earlier part-B run whose nonlinear synthetic problem was infeasible: constraints were built around the linear nominal trajectory.
- A part-B run with a time-shifted warm start on a stage-indexed problem.

Both were benchmark-design errors and are described in the M1 section of `docs/BENCHMARKS.md`.

- **Discarded:** a first `bench_m1_options 2 SC` run. The O1/O3 solvers were built with an HPIPM iteration cap of 100, below the requested `iter_max` of 200, so the wrapper rejected every O1/O3 QP as invalid input. Fixed in `3803fd7`.
- **Superseded reading:** the seed-11 rows in `m1_scaling_c79d4da.txt` and the "7.9 %" row in `m1_ocp_qp_partial.txt` are infeasible QPs, not numerical failures. The diagnosis is in `m1_scaling_diagnosis_c4c3f89.txt`.
- **Discarded (G1):** the first `bench_g1_standing` closed-loop run. The judge's `soleState` reused one Jacobian for both feet, and `getFrameJacobian` writes only the columns of the frame's support chain, so stale columns corrupted the sole velocities. Fixed in `1b27294`. A later intermediate run at `55c3881` is superseded by `g1_standing_160735b.txt`, which repeats it and adds variants.

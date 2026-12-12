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

**Superseded runs, not included:**
- An earlier part-B run whose nonlinear synthetic problem was infeasible: constraints were built around the linear nominal trajectory.
- A part-B run with a time-shifted warm start on a stage-indexed problem.

Both were benchmark-design errors and are described in the M1 section of `docs/BENCHMARKS.md`.

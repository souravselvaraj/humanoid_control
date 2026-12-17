# Acceptance criteria of the stage-2a program, against the simulated robot (written 2026-12-17, before the runs; D-073)

Object: `g1_stage2a_damping` of the commit named in the result, `config/stage2a_damping.conf` with a duration of 6 s and 5 s to confirm (the
test changes nothing else). Simulated robot: `g1_dds_plant --hang --robot-stream --motion-mode released`, loopback. Judged by
`scripts/stage2a_matrix.py` from the **simulated robot's witness log** (every command it received, from its start) and its log of
published states, never from the program's own output. Every scenario three times; every run has to pass. **Loopback says nothing
about what the real firmware does when commands stop.**

| | criterion |
|---|---|
| W1 | every command that reaches the robot is pure damping: valid checksum, mode_machine 4, mode_pr 0, mode 1 on every used slot, kp = tau = dq = 0, 0 < kd ≤ the configured value (≤ 3, Unitree's passive value), unused slots and reserved fields zero |
| W2 | nothing before the operator typed the code; nothing at all where the program must refuse |
| W3 | nothing after the end: after a signal at most 5 ms, after a fault in the stream at most 14 ms (lost, frozen, 14 ms late: the 10 ms age limit, one tick, one message) or 4 ms (corrupt, motor fault: one message, one tick), after another writer appears at most 200 ms (the watch looks every 100 ms; a foreign message stops it at once) |
| W4 | the normal end: active for the configured duration (−10 ms), 500 commands per second (± 1 %) |
| W5 | after the program was descheduled for 30 ms: no catch-up (no two commands within 1 ms), it stops |
| exit | 0 duration reached; 1 refused; 2 aborted; 130 signal |

| scenario | expected |
|---|---|
| normal end | 0, W1, W2, W4 |
| SIGINT, SIGTERM, SIGHUP 2 s after the start of damping | 130, silence within 5 ms |
| wrong code typed; stdin not a terminal; a gain above 3 in the configuration | 1, nothing sent |
| the robot's motion controller active; no motion_switcher service (no answer); another writer on rt/lowcmd from the start | 1, nothing sent |
| another writer appears while active | 2, within 200 ms |
| wrong revision; wrong ankle mode | 1, nothing sent |
| stream lost, frozen, 14 ms late, corrupt; motor fault code | 2, within 14 / 14 / 14 / 4 / 4 ms |
| every message twice; every 20th slot missing (950 usable states per s, the limit is 900) | 0: these are not faults |
| the program descheduled for 30 ms | 2, W5 |
| one state per 2 ms (500 per s) | 1: the program needs the robot's 1000 per s |
| SIGKILL | documented only: nothing can be said after it; the stream simply stops |
| forbidden commands pushed through the sender (test-only probe: kp, tau, dq, kd above, zero, negative, NaN, unused slot, header, ankle mode, reserved, mode 0, checksum) | none reaches the robot; the valid ones do |

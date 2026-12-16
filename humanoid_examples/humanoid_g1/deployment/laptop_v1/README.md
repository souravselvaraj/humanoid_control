# laptop_v1: conservative deployment configuration (candidate: validation over DDS on an idle machine is pending; nothing hardware-validated)

For the controller running on the laptop: standing, and walking up to 0.1 m/s forward, 0.05 m/s sideways, 0.2 rad/s turning.
RTI-1, serial MPC, weighted WBC, shipped references and estimator. Same trajectories, bit for bit, as the shipped
configuration in lockstep simulation. Profile C (faster walking) and everything experimental is off.

Run: `g1_dds_control --deployment DIR` (loopback only; there is no hardware option). Every file is checked against
`MANIFEST.sha256`; overrides are refused. A change is a new deployment under a new name (`scripts/freeze_deployment.sh`).

**Not settled, and not to be read as hardware values:**
- `mode_machine = 4` is assumed; the robot's revision has not been read.
- Torque limits come from simulated runs and the URDF, not from the motors (ankles in PR mode in particular).
- The controller commands pure joint torques at 500 Hz (kp = kd = 0). Joint friction, the motors' torque accuracy, and what the
  firmware does when commands stop are unknown.
- The supervisor's joint hold uses 300 N m/rad and 5 N m s/rad, several times the gains of Unitree's example (40 to 100, 1 to 2).
- All supervisor thresholds are simulation candidates (`mpc.conf`, [safety]).
- A lost link ends in damping within about 10 ms: a free-standing robot falls. Gantry only.
- A forward push of 10 N s while standing with sensor noise makes it fall in about half of the simulated runs.

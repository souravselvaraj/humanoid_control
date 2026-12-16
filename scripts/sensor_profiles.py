"""Sensor errors of the simulated robot, as simulation.* keys (docs/DECISIONS.md D-046, D-071).

ACCEPTANCE: what every acceptance run since D-046 used: twice the nominal noise plus constant biases drawn from the seed.
REST: what the physical robot showed at rest with motors that were not driven (2026-12-16). A lower bound: a walking robot vibrates.
HARDWARE: the larger of both, per sensor, and the robot's own frame offset between the IMU's quaternion and its raw readings.
HARDWARE_B: the same offset the other way round. Which of the two frames is the pelvis's cannot be told from the recordings.
"""
NOMINAL = dict(noise_q=0.001, noise_dq=0.02, noise_gyro=0.005, noise_accel=0.05, noise_orientation=0.002)
ACCEPTANCE = {**{k: 2 * v for k, v in NOMINAL.items()}, 'bias_q': 0.002, 'bias_gyro': 0.005, 'bias_accel': 0.05, 'bias_orientation': 0.005}
FRAME = '-0.0160 -0.0085 0'          # [rad] rotation of the gyro and accelerometer triads against the quaternion's frame
FRAME_B = '0.0160 0.0085 0'          # the same, seen as an error of the quaternion
REST = dict(noise_q=3e-5, noise_dq=0.010, noise_gyro=0.0065, noise_accel=0.043, noise_orientation=0.0003, imu_noise_window=3,
            bias_gyro_offset='-0.0032 0.0014 -0.0020', bias_accel_offset='-0.036 -0.006 -0.11', imu_rotation_offset=FRAME, bias_dq=0.0032)
HARDWARE = {**ACCEPTANCE, 'imu_noise_window': 3, 'bias_dq': REST['bias_dq'], 'bias_gyro_offset': REST['bias_gyro_offset'], 'bias_accel_offset': REST['bias_accel_offset'], 'imu_rotation_offset': FRAME}
HARDWARE_B = {**{k: v for k, v in HARDWARE.items() if k != 'imu_rotation_offset'}, 'bias_orientation_offset': FRAME_B}
PROFILES = dict(acceptance=ACCEPTANCE, rest=REST, hardware=HARDWARE, hardware_b=HARDWARE_B)


def args(profile):
    return sum((['--set', f'simulation.{k}={v}'] for k, v in PROFILES[profile].items()), [])

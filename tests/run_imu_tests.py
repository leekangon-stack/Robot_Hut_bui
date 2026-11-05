#!/usr/bin/env python3
"""Build and run the MPU6050 host tests (yaw integration and I2C driver with a simulated sensor)."""
from pathlib import Path
import subprocess, tempfile

root = Path(__file__).resolve().parents[1]
flags = ['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-pedantic', '-Iinclude', '-Itests']
groups = [
    ('yaw', ['tests/test_yaw.cpp', 'src/yaw_tracker.cpp']),
    ('imu', ['tests/test_imu.cpp', 'src/imu_runtime.cpp', 'src/yaw_tracker.cpp',
             'tests/wire_mock.cpp']),
]
with tempfile.TemporaryDirectory(prefix='.imu-tests-', dir=root) as temp:
    for name, sources in groups:
        binary = str(Path(temp) / (name + '.exe'))
        subprocess.run(flags + sources + ['-o', binary], cwd=root, check=True)
        subprocess.run([binary], cwd=root, check=True)
print('All MPU6050 host tests passed. Physical calibration (sign, scale, drift) is separate.')

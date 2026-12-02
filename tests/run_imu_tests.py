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
    ('turn', ['tests/test_turn.cpp', 'src/turn_controller.cpp', 'src/yaw_tracker.cpp']),
    ('zigzag', ['tests/test_zigzag.cpp', 'src/zigzag.cpp', 'src/boot_drive.cpp',
                'src/range_bank.cpp', 'src/turn_controller.cpp', 'src/yaw_tracker.cpp']),
    ('remote', ['tests/test_remote.cpp', 'src/zigzag.cpp', 'src/boot_drive.cpp',
                'src/range_bank.cpp', 'src/turn_controller.cpp', 'src/yaw_tracker.cpp']),
    ('zigzag_sim', ['tests/test_zigzag_sim.cpp', 'src/zigzag.cpp', 'src/boot_drive.cpp',
                    'src/range_bank.cpp', 'src/turn_controller.cpp', 'src/yaw_tracker.cpp']),
]
with tempfile.TemporaryDirectory(prefix='.imu-tests-', dir=root) as temp:
    for name, sources in groups:
        binary = str(Path(temp) / (name + '.exe'))
        subprocess.run(flags + sources + ['-o', binary], cwd=root, check=True)
        subprocess.run([binary], cwd=root, check=True)
print('All MPU6050, turn-to-angle and zigzag simulation tests passed. Real behaviour is measured on the floor.')

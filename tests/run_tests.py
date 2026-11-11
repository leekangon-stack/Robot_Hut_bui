#!/usr/bin/env python3
"""Compile and run behavior tests without an ESP32 or PlatformIO."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
flags = ['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-pedantic',
         '-Iinclude', '-Itests']
with tempfile.TemporaryDirectory(prefix='.host-tests-', dir=root) as temp:
    for name, sources in [
        ('safety', ['tests/test_safety.cpp']),
        ('runtime', ['tests/test_runtime.cpp', 'src/safety_runtime.cpp',
                     'src/main.cpp', 'src/imu_runtime.cpp', 'tests/wire_mock.cpp', 'src/range_bank.cpp', 'src/sonar_sweep.cpp',
                     'src/sonar_runtime.cpp', 'src/status_logger.cpp', 'src/yaw_tracker.cpp', 'src/boot_drive.cpp']),
        ('ranges', ['tests/test_ranges.cpp', 'src/range_bank.cpp']),
        ('log_ring', ['tests/test_log_ring.cpp']),
        ('sonar', ['tests/test_sonar.cpp', 'src/sonar_sweep.cpp', 'src/range_bank.cpp']),
        ('logger', ['tests/test_logger.cpp', 'src/status_logger.cpp', 'src/yaw_tracker.cpp', 'src/range_bank.cpp']),
        ('capture', ['tests/test_capture.cpp', 'src/sonar_runtime.cpp',
                     'src/sonar_sweep.cpp', 'src/range_bank.cpp']),
        ('autonomy', ['tests/test_autonomy.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('avoidance', ['tests/test_avoidance.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('side_guard', ['tests/test_side_guard.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('reverse', ['tests/test_reverse.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('obstacles', ['tests/test_obstacles.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('boot', ['tests/test_boot.cpp', 'src/boot_drive.cpp', 'src/range_bank.cpp']),
        ('startup_runtime', ['tests/test_startup_runtime.cpp', 'src/main.cpp', 'src/imu_runtime.cpp', 'tests/wire_mock.cpp',
                             'src/boot_drive.cpp', 'src/safety_runtime.cpp',
                             'src/range_bank.cpp', 'src/sonar_sweep.cpp',
                             'src/sonar_runtime.cpp', 'src/status_logger.cpp', 'src/yaw_tracker.cpp']),
    ]:
        binary = str(Path(temp) / (name + '.exe'))
        subprocess.run(flags + sources + ['-o', binary], cwd=root, check=True)
        subprocess.run([binary], cwd=root, check=True)
        if name == 'startup_runtime':
            for scenario in ['ir_turn', 'ir_settle', 'reverse', 'ir_reverse',
                             'side_turn_left', 'side_turn_right',
                             'side_reverse_left', 'side_reverse_right', 'side_ir', 'stale_command',
                             'turn_hold_left', 'turn_hold_right',
                             'turn_flicker_left', 'turn_flicker_right', 'autonomy',
                             'backup_turn_left', 'backup_turn_right']:
                subprocess.run([binary, scenario], cwd=root, check=True)
print('All obstacle avoidance host tests passed. Physical acceptance is separate.')

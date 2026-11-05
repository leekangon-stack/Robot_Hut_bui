#!/usr/bin/env python3
"""One-off helper: let tests/run_tests.py link the MPU6050 files.

Run from the project root:  python patch_run_tests.py
It keeps a backup (tests/run_tests.py.bak) and can be run twice safely.
  * every list that has src/status_logger.cpp also gets src/yaw_tracker.cpp
  * every list that has src/main.cpp also gets src/imu_runtime.cpp and tests/wire_mock.cpp
"""
from pathlib import Path
import re, shutil, sys

path = Path('tests/run_tests.py')
if not path.exists():
    sys.exit('tests/run_tests.py not found: run this from the project root.')
text = path.read_text(encoding='utf-8')

def add_after(text, name, extras):
    pattern = re.compile(r"(['\"])" + re.escape(name) + r"\1")
    count = 0
    def repl(m):
        nonlocal count
        q = m.group(1)
        count += 1
        return m.group(0) + ''.join(f', {q}{e}{q}' for e in extras)
    return pattern.sub(repl, text), count

changed = text
total = 0
if 'src/yaw_tracker.cpp' not in changed:
    changed, n = add_after(changed, 'src/status_logger.cpp', ['src/yaw_tracker.cpp'])
    total += n
    print(f'status_logger lists patched: {n}')
if 'src/imu_runtime.cpp' not in changed:
    changed, n = add_after(changed, 'src/main.cpp', ['src/imu_runtime.cpp', 'tests/wire_mock.cpp'])
    total += n
    print(f'main lists patched: {n}')
if changed == text:
    print('Nothing to change (already patched, or the file layout is different).')
    sys.exit(0 if total == 0 and ('src/imu_runtime.cpp' in text) else 1)
shutil.copyfile(path, path.with_suffix('.py.bak'))
path.write_text(changed, encoding='utf-8')
print('Done. Backup: tests/run_tests.py.bak')

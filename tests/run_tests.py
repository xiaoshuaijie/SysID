"""Compile host-only tests and fit temporary synthetic captures; no hardware."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
from tools import host_cxx

suite = root / 'tests/standalone'
compiler = host_cxx()

with tempfile.TemporaryDirectory(prefix='sysid-test-') as folder:
    output = Path(folder)
    for name, source, extra in (
        ('sweep', 'friction_sweep_test.cpp', []),
        ('core', 'motor_sysid_test.cpp', []),
        ('adapter', 'motor_identifier_test.cpp', ['-I', str(suite/'stubs')]),
        ('entry', 'sysid_entry_test.cpp', ['-I', str(suite/'stubs')]),
        ('shared', 'shared_controller_test.cpp', ['-I', str(suite/'stubs')]),
        ('restored', 'restored_equivalence_test.cpp', []),
        ('sampling', 'imu_sampling_test.cpp', ['-I', str(suite/'stubs')]),
    ):
        binary = output/(name + ('.exe' if os.name == 'nt' else ''))
        subprocess.run([compiler, '-std=c++17', '-O2', '-Wall', '-Wextra',
                        '-Werror', *extra, '-I', str(root),
                        str(suite/source), '-o', str(binary)], check=True)
        subprocess.run([str(binary), str(output)], check=True)
    subprocess.run([sys.executable, str(suite/'friction_fit_test.py'), str(output)], check=True)
    subprocess.run([sys.executable, str(suite/'test_identify.py'),
                    str(output)], check=True)
subprocess.run([sys.executable,str(suite/'noisy_interval_fit_test.py')],check=True)
print('All host tests passed. No hardware was accessed.')

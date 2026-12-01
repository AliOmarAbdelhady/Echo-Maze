"""Motor-datagram flag handling of the real SimAdapterNode (4/5-byte parsing, ignored in legacy, used in firmware model).

The checks live in diagnostics/adapter_flag_checks.py and run in a SEPARATE pytest process because
test_script_error_handling.py replaces rclpy.node by a mock inside the shared interpreter. Skipped when the interpreter has
no rclpy (use `source environments/setup_ros2.sh`). No Docker/Gazebo; alternate UDP ports and ROS domain.
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

CHECKS = Path(__file__).resolve().parents[1] / 'diagnostics' / 'adapter_flag_checks.py'


def _has_rclpy():
    return subprocess.run([sys.executable, '-c', 'import rclpy'], capture_output=True).returncode == 0


@pytest.mark.skipif(not _has_rclpy(), reason='rclpy not available in this interpreter (source environments/setup_ros2.sh)')
def test_adapter_motor_flag_handling_in_separate_process():
    env = dict(os.environ, ROS_DOMAIN_ID='78', PYTEST_DISABLE_PLUGIN_AUTOLOAD='1')
    root = str(Path(__file__).resolve().parents[1])
    env['PYTHONPATH'] = os.pathsep.join(filter(None, [env.get('PYTHONPATH'), root]))
    r = subprocess.run([sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', str(CHECKS)], env=env, capture_output=True, text=True, timeout=180)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-1500:]
    assert '12 passed' in r.stdout

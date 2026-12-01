import errno
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

REPO_ROOT = Path(__file__).resolve().parents[4]
SIM_SCRIPTS_DIR = REPO_ROOT / "scripts"
IN_PKG_SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"

# Mock ROS 2 modules if running in an environment without ROS 2 python packages
class MockNode:
    def destroy_node(self):
        pass

mock_rclpy_node = MagicMock()
mock_rclpy_node.Node = MockNode
sys.modules['rclpy.node'] = mock_rclpy_node

for mod in [
    'rclpy', 'rclpy.parameter', 'rclpy.executors',
    'rcl_interfaces', 'rcl_interfaces.msg',
    'geometry_msgs', 'geometry_msgs.msg',
    'sensor_msgs', 'sensor_msgs.msg'
]:
    if mod not in sys.modules:
        sys.modules[mod] = MagicMock()


class TestScriptErrorHandling(unittest.TestCase):
    def setUp(self):
        self.tmpdir = tempfile.mkdtemp()
        self.bin_dir = Path(self.tmpdir) / "bin"
        self.bin_dir.mkdir(parents=True, exist_ok=True)

    def tearDown(self):
        shutil.rmtree(self.tmpdir, ignore_errors=True)

    def test_spawn_robot_fails_on_missing_model(self):
        """Test spawn_robot.sh exits non-zero and prints error if model SDF is missing."""
        script = SIM_SCRIPTS_DIR / "spawn_robot.sh"
        with tempfile.TemporaryDirectory() as td:
            dummy_script = Path(td) / "spawn_robot.sh"
            content = script.read_text().replace(
                'MODEL_PATH="${WORKSPACE_ROOT}/ros2_ws/src/echomaze_sim/models/echomaze_robot/model.sdf"',
                f'MODEL_PATH="{td}/missing_model.sdf"'
            )
            dummy_script.write_text(content)
            dummy_script.chmod(0o755)
            res = subprocess.run([str(dummy_script)], capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0)
            self.assertIn("Model SDF file not found", res.stderr)

    def test_spawn_robot_fails_when_ros2_missing(self):
        """Test spawn_robot.sh exits non-zero with error when ros2 is not in PATH."""
        script = SIM_SCRIPTS_DIR / "spawn_robot.sh"
        res = subprocess.run(
            ["bash", str(script)],
            # ECHOMAZE_SKIP_ROS_SOURCE: where /opt/ros/jazzy exists (the dev container) the script
            # would otherwise source it, find ros2 and block waiting for a Gazebo world.
            env={"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "ECHOMAZE_SKIP_ROS_SOURCE": "1"},
            capture_output=True,
            text=True,
            timeout=30,
        )
        self.assertNotEqual(res.returncode, 0)
        self.assertIn("'ros2' command not found", res.stderr)

    def test_sim_up_detects_and_fails_on_bridge_startup_failure(self):
        """Test sim_up.sh detects immediate startup failure of ros_gz_bridge without hanging."""
        script = SIM_SCRIPTS_DIR / "sim_up.sh"

        mock_gz = self.bin_dir / "gz"
        mock_gz.write_text("#!/usr/bin/env bash\nexec sleep 10\n")
        mock_gz.chmod(0o755)

        mock_ros2 = self.bin_dir / "ros2"
        mock_ros2.write_text("#!/usr/bin/env bash\necho 'Bridge fatal error: invalid config' >&2\nexit 42\n")
        mock_ros2.chmod(0o755)

        env = {
            **os.environ,
            "PATH": f"{self.bin_dir}:{os.environ['PATH']}",
            "ECHOMAZE_SKIP_ROS_SOURCE": "1",
            "GZ_STARTUP_WAIT": "0.1",
            "BRIDGE_STARTUP_WAIT": "0.1",
            "ADAPTER_STARTUP_WAIT": "0.1",
        }

        res = subprocess.run(["bash", str(script)], env=env, capture_output=True, text=True, timeout=5.0)
        self.assertNotEqual(res.returncode, 0)
        self.assertEqual(res.returncode, 42)
        self.assertIn("ros_gz_bridge parameter_bridge", res.stderr)
        self.assertIn("failed during startup or exited prematurely", res.stderr)
        self.assertNotIn("EchoMaze Simulation Active", res.stdout)

    def test_sim_up_monitors_runtime_adapter_crash(self):
        """Test sim_up.sh detects when background sim_adapter exits during runtime."""
        script = SIM_SCRIPTS_DIR / "sim_up.sh"

        mock_gz = self.bin_dir / "gz"
        mock_gz.write_text("#!/usr/bin/env bash\nexec sleep 10\n")
        mock_gz.chmod(0o755)

        mock_ros2 = self.bin_dir / "ros2"
        mock_ros2.write_text("#!/usr/bin/env bash\nexec sleep 10\n")
        mock_ros2.chmod(0o755)

        mock_py = self.bin_dir / "python3"
        mock_py.write_text("""#!/usr/bin/env bash
if [[ "$*" == *"-m echomaze_sim.sim_adapter"* ]]; then
    # Stay alive past startup check (0.1s), then exit with status 17
    sleep 0.25
    exit 17
else
    /usr/bin/python3 "$@"
fi
""")
        mock_py.chmod(0o755)

        env = {
            **os.environ,
            "PATH": f"{self.bin_dir}:{os.environ['PATH']}",
            "ECHOMAZE_SKIP_ROS_SOURCE": "1",
            "GZ_STARTUP_WAIT": "0.1",
            "BRIDGE_STARTUP_WAIT": "0.1",
            "ADAPTER_STARTUP_WAIT": "0.1",
        }

        res = subprocess.run(["bash", str(script)], env=env, capture_output=True, text=True, timeout=5.0)
        self.assertNotEqual(res.returncode, 0)
        self.assertEqual(res.returncode, 17)
        self.assertIn("A monitored simulation process exited with status 17", res.stdout)

    def test_in_package_sim_up_workspace_root_resolution(self):
        """Test that ros2_ws/src/echomaze_sim/scripts/sim_up.sh resolves WORKSPACE_ROOT correctly."""
        script = IN_PKG_SCRIPTS_DIR / "sim_up.sh"
        res = subprocess.run(
            ["bash", str(script)],
            env={**os.environ, "ECHOMAZE_TEST_DRY_RUN": "1"},
            capture_output=True, text=True
        )
        self.assertEqual(res.returncode, 0)
        self.assertIn(f"WORKSPACE_ROOT={REPO_ROOT}", res.stdout)


class TestSimAdapterDestroyNode(unittest.TestCase):
    def test_destroy_node_handles_benign_oserror(self):
        """Test that destroy_node handles benign socket OSError (e.g. EBADF) without crashing."""
        from echomaze_sim.sim_adapter import SimAdapterNode

        node = object.__new__(SimAdapterNode)
        node.sock = MagicMock()
        node.sock.close.side_effect = OSError(errno.EBADF, "Bad file descriptor")
        mock_logger = MagicMock()
        node.get_logger = MagicMock(return_value=mock_logger)

        with patch.object(MockNode, "destroy_node", return_value=None) as mock_super:
            node.destroy_node()
            mock_super.assert_called_once()
            mock_logger.debug.assert_called_once()
            self.assertIn("Benign socket close", mock_logger.debug.call_args[0][0])

    def test_destroy_node_logs_warning_on_unexpected_exception(self):
        """Test that destroy_node logs diagnostic warning on unexpected exception and completes super."""
        from echomaze_sim.sim_adapter import SimAdapterNode

        node = object.__new__(SimAdapterNode)
        node.sock = MagicMock()
        node.sock.close.side_effect = RuntimeError("Unexpected driver error")
        mock_logger = MagicMock()
        node.get_logger = MagicMock(return_value=mock_logger)

        with patch.object(MockNode, "destroy_node", return_value=None) as mock_super:
            node.destroy_node()
            mock_super.assert_called_once()
            mock_logger.warning.assert_called_once()
            self.assertIn("Unexpected error closing socket", mock_logger.warning.call_args[0][0])


if __name__ == "__main__":
    unittest.main()

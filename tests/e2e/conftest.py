from __future__ import annotations

import json
import hashlib
import functools
import os
import signal
import select
import subprocess
import re
import time
from pathlib import Path

import httpx
import pytest

ROOT = Path(__file__).resolve().parents[2]
E2E_DOMAIN = os.getenv("ECHOMAZE_E2E_DOMAIN", "42")
BASE_URL = os.getenv("ECHOMAZE_BASE_URL", "http://127.0.0.1:8080").rstrip("/")



# Editable installs use egg-links. Pin both their launch artifacts and the source
# packages they import so a source edit cannot bypass the freeze check.
MANIFEST_CHECKS = {
    'ros2_ws/install/echomaze_interfaces': ('b5e8058fc63fbe3e452758b26b6b10bafe6e58169a801eaca0310a78e67dcadc', 201),
    'ros2_ws/install/echomaze_bridge': ('0a860391bb88e3cec7472b8e8a2a0e39e3dd0bf5f6302ab281a1846cf01fe1d2', 16),
    'ros2_ws/install/echomaze_brain': ('366e54b980dcc87d3f5441bbeb0015cc83ff8319409410877c3b339954692f3d', 16),
    'ros2_ws/install/echomaze_ui_bridge': ('436dce5a9526aad9938ab08e1b8e544081d64f0549e7c2d507251775a95d747c', 16),
    'ros2_ws/install/echomaze_sim': ('dbccaba5ea4fd4d877324c737bfe864d82e3d61f1190d63cf6d26323b08f396e', 32),
    'ros2_ws/src/echomaze_bridge/echomaze_bridge': ('9b468a0cb24f71c35af7af5f6d93660a0a4f31c20834ac2f80003b6a84b362e2', 3),
    'ros2_ws/src/echomaze_brain/echomaze_brain': ('6b1a2d94115002bc82d974a975f8bb36160752ea902874eee1de10308b6ce6ff', 13),
    'ros2_ws/src/echomaze_ui_bridge/echomaze_ui_bridge': ('26e2bdfb45115da9b134f89726b7fd69f93872e0bac5c48fa384f9b26b4cbd5b', 3),
    'ros2_ws/src/echomaze_sim/echomaze_sim': ('d012c511b3afb3c00abe77c18ff8bb49b53eaedea839b6486d5c5ad779dcf000', 6),
    'ros2_ws/src/echomaze_sim/models': ('8f3eb32eae15fda0ff3823c26280c51d92afad732171814137f88233f1a576a1', 2),
    'ros2_ws/src/echomaze_sim/config': ('5821522c411d6a1e4a13de1185b0058ec982dc62f2a6c4fc6e271af4ca917eec', 1),
    'apps/web/dist': ('4583531e752d5e06cf21305e4b846259cec6dc1d271f53959349dc93ef2fc013', 3),
}
EXPECTED_FW_SHA = '767251a1e6db1b15ed6f0de5bd7b12a564a1b5c09d94074708fe8766f2fccd25'


def _compute_tree_hash(dirpath: Path, exclude_pyc: bool = True) -> tuple[int, str]:
    entries = []
    for root, dirs, files in os.walk(dirpath):
        for f in files:
            if exclude_pyc and (f.endswith('.pyc') or '__pycache__' in root):
                continue
            full = os.path.join(root, f)
            rel = os.path.relpath(full, dirpath)
            with open(full, 'rb') as fp:
                h = hashlib.sha256(fp.read()).hexdigest()
            entries.append((rel, h))
    entries.sort(key=lambda x: x[0])
    lines = ''.join(f'{h}  {rel}\n' for rel, h in entries)
    return len(entries), hashlib.sha256(lines.encode()).hexdigest()


def verify_manifest(root: Path, node) -> None:
    # 1. native_sim /proc exe sha256
    fw_pid = None
    pid_file = root / 'logs/e2e-pids/firmware.pid'
    if pid_file.exists():
        try:
            p = int(pid_file.read_text().strip())
            if Path(f'/proc/{p}/exe').exists():
                fw_pid = p
        except Exception:
            pass
    if not fw_pid:
        res = subprocess.run(['pgrep', '-f', 'native_sim/program'], capture_output=True, text=True)
        pids = [int(p) for p in res.stdout.split() if p.isdigit()]
        if pids:
            fw_pid = pids[-1]
    assert fw_pid, 'native_sim firmware process PID not found'
    proc_exe = Path(f'/proc/{fw_pid}/exe')
    assert proc_exe.exists(), f'/proc/{fw_pid}/exe not found'
    fw_sha = hashlib.sha256(proc_exe.read_bytes()).hexdigest()
    assert fw_sha == EXPECTED_FW_SHA, f'native_sim exe hash mismatch: {fw_sha} != {EXPECTED_FW_SHA}'

    # 2. adapter sonar_model
    adapter_log = root / 'logs/sim_adapter.log'
    assert adapter_log.exists(), 'sim_adapter.log missing'
    log_text = adapter_log.read_text(errors='replace')
    assert 'ValueError' not in log_text, 'sim_adapter crashed on sonar_model'

    # 3. install tree hashes
    for rel, (exp_h, exp_n) in MANIFEST_CHECKS.items():
        n, h = _compute_tree_hash(root / rel)
        assert n == exp_n and h == exp_h, f'{rel} tree mismatch: {n}/{h} vs {exp_n}/{exp_h}'

    manifest_log = root / 'logs/full/manifest-check.log'
    manifest_log.parent.mkdir(parents=True, exist_ok=True)
    with manifest_log.open('a') as ml:
        ml.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} - {node.nodeid}: native_sim={fw_sha[:8]} OK, all install trees MATCH, adapter sonar_model=firmware_timed\n")
    node.add_report_section('call', 'freeze manifest', f'OK native_sim={fw_sha[:8]} install_trees=MATCH sonar_model=firmware')


def _alarm_handler(_signum, _frame):
    raise TimeoutError("E2E scenario deadline exceeded")


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    if report.when == "call":
        item.rep_call = report


def scenario_timeout(seconds: int):
    """Hard per-scenario wall-clock limit (Linux/POSIX runner)."""
    def decorate(fn):
        @functools.wraps(fn)
        def wrapped(*args, **kwargs):
            previous = signal.signal(signal.SIGALRM, _alarm_handler)
            signal.alarm(seconds)
            try:
                return fn(*args, **kwargs)
            finally:
                signal.alarm(0)
                signal.signal(signal.SIGALRM, previous)
        wrapped.__name__ = fn.__name__
        wrapped.__doc__ = fn.__doc__
        return wrapped
    return decorate


@pytest.fixture
def stack(request):
    """Start an isolated E2E stack for the requested deterministic maze."""
    param = tuple(getattr(request, "param", (4, 42, 0.0)))
    size, seed, loops = param[:3]
    exit_spec = param[3] if len(param) > 3 else None  # "ROW,COL,SIDE" -> Escape-mode maze
    down = subprocess.run([str(ROOT / "scripts/e2e_down.sh")], cwd=ROOT, text=True,
                          capture_output=True, timeout=20)
    assert down.returncode == 0, down.stdout + down.stderr
    command = [str(ROOT / "scripts/e2e_up.sh"), "--size", str(size), "--seed", str(seed), "--loops", str(loops)]
    tag = f"{size}x{size}-seed-{seed}"
    if exit_spec:
        command += ["--exit", exit_spec]
        tag += "-exit-" + exit_spec.replace(",", "-")
    try:
        up = subprocess.run(command, cwd=ROOT, text=True, capture_output=True, timeout=180)
    except BaseException:
        subprocess.run([str(ROOT / "scripts/e2e_down.sh")], cwd=ROOT, text=True,
                       capture_output=True, timeout=30)
        raise
    assert up.returncode == 0, up.stdout + up.stderr
    verify_manifest(ROOT, request.node)
    trace_dir = ROOT / "logs/e2e-traces"
    trace_dir.mkdir(parents=True, exist_ok=True)
    run_id = os.getenv("ECHOMAZE_E2E_RUN_ID", f"{time.strftime('%Y%m%d-%H%M%S')}-{os.getpid()}")
    trace_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", f"{run_id}-{request.node.nodeid}")
    trace_csv = trace_dir / f"{trace_name}.csv"
    trace_log = trace_dir / f"{trace_name}.log"
    trace_failed = trace_dir / f"{trace_name}.failed"
    trace_failed.unlink(missing_ok=True)
    trace_env = dict(os.environ, ECHOMAZE_E2E_ROOT=str(ROOT), ROS_DOMAIN_ID=E2E_DOMAIN)
    with trace_log.open("w") as trace_output:
        tracer = subprocess.Popen(
            ["bash", "-lc", 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; exec python3 tests/e2e/pose_divergence_trace.py "$@"', "_",
             "--csv", str(trace_csv), "--maze-json", str(ROOT / f"logs/maze/maze-{tag}.json"),
             "--failed-file", str(trace_failed)],
            cwd=ROOT, env=trace_env, stdout=trace_output, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    rtf_csv = trace_dir / f"{trace_name}.rtf.csv"
    rtf_log = trace_dir / f"{trace_name}.rtf.log"
    with rtf_log.open("w") as rtf_output:
        rtf = subprocess.Popen(
            ["python3", str(ROOT / "tests/e2e/rtf_sampler.py"), "--csv", str(rtf_csv)],
            cwd=ROOT, stdout=rtf_output, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        yield {
            "size": size,
            "seed": seed,
            "loops": loops,
            "exit": exit_spec,
            "maze": json.loads((ROOT / f"logs/maze/maze-{tag}.json").read_text()),
            "base_url": BASE_URL,
        }
    finally:
        call_report = getattr(request.node, "rep_call", None)
        failed = bool(call_report and call_report.failed)
        if failed:
            trace_failed.touch()
        if rtf.poll() is None:
            os.killpg(rtf.pid, signal.SIGTERM)
            try:
                rtf.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(rtf.pid, signal.SIGKILL)
                rtf.wait(timeout=2)
        rtf_text = rtf_log.read_text(errors="replace").strip() if rtf_log.exists() else ""
        rtf_line = next((l for l in rtf_text.splitlines() if l.startswith("RTF_SUMMARY")), "RTF_SUMMARY unavailable")
        request.node.add_report_section("call", "gazebo rtf", rtf_line)
        request.node.user_properties.append(("rtf", rtf_line))
        with (trace_dir / f"{run_id}-rtf-summary.tsv").open("a") as rtf_index:
            rtf_index.write(f"{request.node.nodeid}\t{rtf_line}\n")
        if tracer.poll() is None:
            os.killpg(tracer.pid, signal.SIGTERM)
            try:
                tracer.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(tracer.pid, signal.SIGKILL)
                tracer.wait(timeout=2)
        if failed:
            trace_text = trace_log.read_text(errors="replace") if trace_log.exists() else ""
            first = next((line for line in trace_text.splitlines() if line.startswith("FIRST_DIVERGENCE")), None)
            report_line = first or f"pose divergence trace did not report a first divergence; see {trace_csv} and {trace_log}"
            print(report_line)
            request.node.add_report_section("call", "pose divergence trace", report_line)
        subprocess.run([str(ROOT / "scripts/e2e_down.sh")], cwd=ROOT, text=True,
                       capture_output=True, timeout=30)


@pytest.fixture
def api(stack):
    with httpx.Client(base_url=stack["base_url"], timeout=3.0) as client:
        response = client.get("/api/status")
        assert response.status_code == 200, response.text
        yield client


def ros_command(*args: str, timeout: float = 8.0) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = os.getenv("ECHOMAZE_E2E_DOMAIN", "42")
    env["ECHOMAZE_E2E_ROOT"] = str(ROOT)
    wrapper = ["bash", "-lc", 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; exec "$@"', "_", *args]
    return subprocess.run(wrapper, cwd=ROOT, env=env, text=True, capture_output=True, timeout=timeout)


class OdomWatcher:
    """Read Gazebo plant odometry from a dedicated ROS subscriber process."""
    def __init__(self):
        env = dict(os.environ, ECHOMAZE_E2E_ROOT=str(ROOT), ROS_DOMAIN_ID=E2E_DOMAIN)
        self.proc = subprocess.Popen(
            ["bash", "-lc", 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; exec python3 tests/e2e/odom_watch.py'],
            cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=1,
            start_new_session=True,
        )
        # The subscriber process needs seconds to start; block until /odom flows so a short
        # motion burst right after construction is not missed.
        self.next(15.0)

    def next(self, timeout: float = 2.0) -> dict:
        if not self.proc.stdout:
            raise AssertionError("Gazebo odometry reader has no stdout")
        ready, _, _ = select.select([self.proc.stdout], [], [], timeout)
        if not ready:
            err = self.proc.stderr.read() if self.proc.poll() is not None and self.proc.stderr else ""
            raise AssertionError(f"no Gazebo /odom sample within {timeout}s: {err}")
        return json.loads(self.proc.stdout.readline())

    def wait_velocity(self, predicate, timeout: float, reason: str) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                frame = self.next(min(0.1, max(0.01, deadline - time.monotonic())))
            except AssertionError as exc:
                if "no Gazebo /odom sample" in str(exc):
                    continue
                raise
            if predicate(float(frame["vx"])):
                return frame
        raise AssertionError(reason)

    def close(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGTERM)
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait(timeout=2)


class MazeStateWatcher:
    """Subscribe continuously so short explore/return/speed-run stages are seen."""
    def __init__(self):
        env = dict(os.environ, ECHOMAZE_E2E_ROOT=str(ROOT), ROS_DOMAIN_ID=E2E_DOMAIN)
        self.proc = subprocess.Popen(
            ["bash", "-lc", 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; exec python3 tests/e2e/maze_state_watch.py'],
            cwd=ROOT, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=1,
            start_new_session=True,
        )

    def next(self, timeout: float = 3.0) -> dict:
        if not self.proc.stdout:
            raise AssertionError("maze state reader has no stdout")
        ready, _, _ = select.select([self.proc.stdout], [], [], timeout)
        if not ready:
            err = self.proc.stderr.read() if self.proc.poll() is not None and self.proc.stderr else ""
            raise AssertionError(f"no /maze/state event within {timeout}s: {err}")
        return json.loads(self.proc.stdout.readline())

    def close(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGTERM)
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait(timeout=2)


def start_maze() -> None:
    start = ros_command("ros2", "service", "call", "/maze/start", "std_srvs/srv/Trigger", "{}")
    out = start.stdout.lower()
    assert start.returncode == 0 and ("success: true" in out or "success=true" in out), start.stdout + start.stderr


def maze_state(timeout: float = 4) -> dict:
    field = ros_command("ros2", "topic", "echo", "/maze/state", "--once", "--field", "data", timeout=timeout)
    assert field.returncode == 0, field.stdout + field.stderr
    text = field.stdout.strip()
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        for line in text.splitlines():
            line = line.strip()
            if line.startswith("{") and line.endswith("}"):
                return json.loads(line)
        raise


def arm_and_wait(timeout: float = 6.0, start_row: int = 0, start_col: int = 0, start_heading: int = 0) -> None:
    """ARM through the API and wait until /api/status shows the firmware really armed (it lags ~1 s)."""
    try:
        st = httpx.get(f"{BASE_URL}/api/status", timeout=3).json()
        if not st.get("armed"):
            httpx.post(
                f"{BASE_URL}/api/brain/realign",
                json={"start_row": start_row, "start_col": start_col, "start_heading": start_heading},
                timeout=5,
            )
    except Exception:
        pass
    httpx.post(f"{BASE_URL}/api/arm", timeout=3).raise_for_status()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if httpx.get(f"{BASE_URL}/api/status", timeout=3).json().get("armed"):
            return
        time.sleep(0.2)
    raise AssertionError("robot did not report armed within %.0fs of POST /api/arm" % timeout)


def trigger_solve(timeout: int = 600) -> dict:
    arm_and_wait()          # motion needs ARM since the firmware state is propagated end to end
    watcher = MazeStateWatcher()
    try:
        watcher.next(timeout=8)  # await DDS discovery and the initial brain state
        start_maze()
        deadline = time.monotonic() + timeout
        latest = None
        stages = []
        while time.monotonic() < deadline:
            try:
                latest = watcher.next(timeout=2)
            except AssertionError:
                continue
            stage = latest.get("stage")
            if stage and stage != "IDLE" and (not stages or stages[-1] != stage):
                stages.append(stage)   # IDLE is the pre-start state, not a run stage
            if stage in ("COMPLETED", "FAULT"):
                latest["_observed_stages"] = stages
                return latest
        raise AssertionError(f"Maze solve did not reach COMPLETED within {timeout}s; latest state={latest!r}")
    finally:
        watcher.close()


def bfs_distance(maze: dict) -> tuple[int, list[tuple[int, int]]]:
    cells = maze["cells"]
    rows, cols = maze["metadata"]["rows"], maze["metadata"]["cols"]
    start = tuple(maze["metadata"]["start_cell"])
    goals = {tuple(cell) for cell in maze["metadata"]["goal_cells"]}
    edges = {"north": (1, 0), "east": (0, 1), "south": (-1, 0), "west": (0, -1)}
    queue = [start]
    parent = {start: None}
    for r, c in queue:
        if (r, c) in goals:
            path = []
            cur = (r, c)
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return len(path) - 1, path
        for wall, (dr, dc) in edges.items():
            nxt = (r + dr, c + dc)
            if not cells[r][c][wall] and 0 <= nxt[0] < rows and 0 <= nxt[1] < cols and nxt not in parent:
                parent[nxt] = (r, c)
                queue.append(nxt)
    raise AssertionError("Ground-truth goal is unreachable")


def assert_solved_against_oracle(state: dict, maze: dict) -> None:
    """/maze/start = explore to the goal, stage COMPLETED (no RETURNING/SPEED_RUN; design decision).

    Verdict is Gazebo ground truth: the robot must physically stand in a goal cell. If the brain also
    exports a planned_path it must be a valid walk on the ground-truth wall graph ending in a goal cell.
    """
    from modes_support import at_cell, settle
    assert state.get("stage") == "COMPLETED", f"brain ended in {state.get('stage')}: {state}"
    stages = state.get("_observed_stages")
    if stages is not None:
        assert stages == ["EXPLORING", "COMPLETED"], f"unexpected stage sequence {stages}"
    goals = [tuple(c) for c in maze["metadata"]["goal_cells"]]
    pose = settle()
    assert any(at_cell(maze, pose, r, c, 0.2) for r, c in goals), (
        f"brain says COMPLETED but Gazebo ground truth {pose} is not in goal cells {goals}")
    path = state.get("planned_path")
    if path:
        cells = maze["cells"]
        edges = {(1, 0): "north", (0, 1): "east", (-1, 0): "south", (0, -1): "west"}
        for (r0, c0), (r1, c1) in zip(path, path[1:]):
            side = edges.get((r1 - r0, c1 - c0))
            assert side and not cells[r0][c0][side], f"planned_path step {(r0, c0)}->{(r1, c1)} crosses a wall"
        assert tuple(path[-1]) in goals, f"planned_path ends at {path[-1]}, not a goal cell"


@pytest.fixture
def component_restart():
    def restart(name: str, command: list[str], timeout: int = 35) -> None:
        pid_file = ROOT / "logs/e2e-pids" / f"{name}.pid"
        log_path = ROOT / f"logs/{name}.log"
        old_log_size = log_path.stat().st_size if log_path.exists() else 0
        pid = int(pid_file.read_text())
        try:
            os.killpg(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            try:
                os.killpg(pid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.1)
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = os.getenv("ECHOMAZE_E2E_DOMAIN", "42")
        env["ECHOMAZE_E2E_ROOT"] = str(ROOT)
        wrapper = ['bash', '-lc', 'source "$ECHOMAZE_E2E_ROOT/environments/setup_ros2.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID; exec "$@"', '_', *command]
        with (ROOT / f"logs/{name}.log").open("ab") as log:
            proc = subprocess.Popen(wrapper, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        pid_file.write_text(f"{proc.pid}\n")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise AssertionError(f"{name} exited {proc.returncode}; see logs/{name}.log")
            if name == "ui_bridge":
                try:
                    if httpx.get(f"{BASE_URL}/api/status", timeout=0.5).status_code == 200:
                        return
                except httpx.HTTPError:
                    pass
            else:
                nodes = ros_command("ros2", "node", "list", timeout=4)
                expected = "echomaze_bridge" if name == "echomaze_bridge" else "echomaze_ui_bridge"
                current_log = log_path.read_text(errors="replace") if log_path.exists() else ""
                if name == "echomaze_bridge" and len(current_log) > old_log_size and "CONNECTED" in current_log[old_log_size:]:
                    return
                if name != "echomaze_bridge" and nodes.returncode == 0 and expected in nodes.stdout:
                    return
            time.sleep(0.5)
        raise AssertionError(f"{name} did not recover within {timeout}s")
    return restart

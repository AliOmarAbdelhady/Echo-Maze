"""
conftest.py
~~~~~~~~~~~
Pytest configuration and shared fixtures for the EchoMaze Golden Contract Suite.
Validates the canonical HTTP REST and WebSocket contracts against an explicitly
started EchoMaze UI bridge. The retired Rust car-gateway is never auto-started.
"""

from __future__ import annotations
import asyncio
import json
import os
import signal
import subprocess
import time
from pathlib import Path
from typing import Any, AsyncGenerator, Callable, Dict, Generator
import httpx
import jsonschema
import pytest

SCHEMA_DIR = Path(__file__).resolve().parent / "schemas"
# Cache loaded JSON schemas
_LOADED_SCHEMAS: Dict[str, Dict[str, Any]] = {}


def load_schema(name: str) -> Dict[str, Any]:
    """Loads a JSON schema from tests/contract/schemas/<name>.json."""
    if name not in _LOADED_SCHEMAS:
        schema_path = SCHEMA_DIR / f"{name}.json"
        if not schema_path.exists():
            raise FileNotFoundError(f"Schema file not found: {schema_path}")
        with open(schema_path, "r", encoding="utf-8") as f:
            _LOADED_SCHEMAS[name] = json.load(f)
    return _LOADED_SCHEMAS[name]


@pytest.fixture(scope="session")
def validate_schema() -> Callable[[Any, str], None]:
    """Fixture returning a function to validate data against a named schema."""
    def _validate(instance: Any, schema_name: str) -> None:
        schema = load_schema(schema_name)
        jsonschema.validate(instance=instance, schema=schema)
    return _validate


REPO_ROOT = Path(__file__).resolve().parents[2]
CONTRACT_DOMAIN_ID = "97"          # hermetic modes never touch the E2E domain 42
FAKE_ROS_PORT = int(os.getenv("ECHOMAZE_FAKE_ROS_PORT", "8097"))
NO_ROS_PORT = int(os.getenv("ECHOMAZE_NO_ROS_PORT", "18097"))


def _ros_cmd(command: str, port: int) -> list:
    """Shell command that runs `command` inside the project's ROS environment on domain 97."""
    script = (
        f"cd '{REPO_ROOT}' && source environments/setup_ros2.sh >/dev/null 2>&1 && "
        f"source ros2_ws/install/local_setup.bash && "
        # Optional overlay (e.g. an isolated colcon --install-base) sourced AFTER the shared install so it wins.
        f"{'source ' + os.environ['ECHOMAZE_ROS_INSTALL'] + '/local_setup.bash && ' if os.getenv('ECHOMAZE_ROS_INSTALL') else ''}"
        f"export ROS_DOMAIN_ID={CONTRACT_DOMAIN_ID} PORT={port} && exec {command}"
    )
    return ["bash", "-c", script]


def _spawn(command: str, port: int, logfile: Path) -> subprocess.Popen:
    logfile.parent.mkdir(parents=True, exist_ok=True)
    return subprocess.Popen(_ros_cmd(command, port), stdout=open(logfile, "wb"), stderr=subprocess.STDOUT,
                            start_new_session=True, env={k: v for k, v in os.environ.items()
                                                         if k not in ("PYTHONPATH", "VIRTUAL_ENV")})


def _terminate(proc: subprocess.Popen) -> None:
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:
                pass


def _wait_status(url: str, proc: subprocess.Popen, timeout: float = 40.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            pytest.fail(f"hermetic server exited early (rc={proc.returncode}); see tests/contract/.logs/")
        try:
            if httpx.get(f"{url}/api/status", timeout=1.0).status_code == 200:
                return
        except httpx.HTTPError:
            pass
        time.sleep(0.3)
    pytest.fail(f"hermetic server at {url} did not become ready in {timeout}s")


def _wait_ros_services(url: str, timeout: float = 30.0) -> None:
    """DISARM is idempotent and safe: it returns 200 only once the bridge sees the fake /disarm service."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if httpx.post(f"{url}/api/disarm", timeout=2.0).status_code == 200:
                return
        except httpx.HTTPError:
            pass
        time.sleep(0.3)
    pytest.fail("UI bridge never discovered the fake ROS services (/disarm)")


@pytest.fixture(scope="session")
def base_url() -> Generator[str, None, None]:
    """
    Target HTTP base URL. Two modes (ECHOMAZE_CONTRACT_MODE):
      * unset / "external" (default): the explicitly started UI bridge at ECHOMAZE_BASE_URL
        (default http://127.0.0.1:8080). Used for the real-stack run (E2E S10). Nothing is started.
      * "fake-ros": hermetic. Starts the REAL echomaze_ui_bridge ROS node on :FAKE_ROS_PORT (8097) plus
        fake_ros/fake_robot_node.py serving the real service/topic interfaces, ROS_DOMAIN_ID=97.
    The retired Rust car-gateway is never started.
    """
    mode = os.getenv("ECHOMAZE_CONTRACT_MODE", "external").strip().lower()
    if mode == "fake-ros":
        logs = Path(__file__).resolve().parent / ".logs"
        url = f"http://127.0.0.1:{FAKE_ROS_PORT}"
        fake = _spawn("python tests/contract/fake_ros/fake_robot_node.py", FAKE_ROS_PORT, logs / "fake_robot.log")
        ui = _spawn("python -m echomaze_ui_bridge.ui_bridge_node", FAKE_ROS_PORT, logs / "ui_bridge.log")
        try:
            _wait_status(url, ui)
            _wait_ros_services(url)
            yield url
        finally:
            _terminate(ui)
            _terminate(fake)
        return
    if mode != "external":
        pytest.fail(f"Unknown ECHOMAZE_CONTRACT_MODE={mode!r}; use 'external' or 'fake-ros'")

    target = os.getenv("ECHOMAZE_BASE_URL", "http://127.0.0.1:8080").rstrip("/")
    try:
        r = httpx.get(f"{target}/api/status", timeout=1.0)
        if r.status_code == 200:
            yield target
            return
    except httpx.HTTPError:
        pass

    pytest.fail(
        f"No responsive backend found at {target}. Start echomaze_ui_bridge explicitly (or set "
        "ECHOMAZE_CONTRACT_MODE=fake-ros); the legacy Rust car-gateway is retired and is never auto-started."
    )


@pytest.fixture(scope="session")
def no_ros_url() -> Generator[str, None, None]:
    """Hermetic UI bridge with NO ROS node attached (standalone FastAPI app) on :NO_ROS_PORT (18097)."""
    logs = Path(__file__).resolve().parent / ".logs"
    url = f"http://127.0.0.1:{NO_ROS_PORT}"
    proc = _spawn(f"python -m uvicorn echomaze_ui_bridge.server:app --host 127.0.0.1 --port {NO_ROS_PORT}",
                  NO_ROS_PORT, logs / "ui_bridge_no_ros.log")
    try:
        _wait_status(url, proc)
        yield url
    finally:
        _terminate(proc)


async def _wait_api_status(client: httpx.AsyncClient, key: str, value, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if (await client.get("/api/status")).json().get(key) == value:
            return True
        await asyncio.sleep(0.05)
    return False


@pytest.fixture
def arm_and_wait():
    """Place the robot (POST /api/brain/realign, accepted only while DISARMED), ARM, then wait until firmware
    telemetry reports ARMED (ARM's ACK is transmission, not state). Every DISARMED->ARM cycle needs the
    realign: a fresh ARM resets the firmware heading reference and the brain frame must be re-declared."""
    async def _arm(client: httpx.AsyncClient, timeout: float = 5.0) -> httpx.Response:
        await client.post("/api/disarm")
        await _wait_api_status(client, "armed", False, timeout)
        deadline = time.monotonic() + timeout
        placed = None
        while time.monotonic() < deadline:
            placed = await client.post("/api/brain/realign", json={"start_row": 0, "start_col": 0, "start_heading": 0})
            if placed.status_code == 200:
                break
            await asyncio.sleep(0.05)
        assert placed is not None and placed.status_code == 200, f"realign failed: {placed.status_code if placed else None} {placed.text if placed else None}"
        res = await client.post("/api/arm")
        assert res.status_code == 200, f"ARM failed: {res.status_code} {res.text}"
        assert await _wait_api_status(client, "armed", True, timeout), "firmware telemetry never reported ARMED after a successful ARM"
        return res
    return _arm


@pytest.fixture
def disarm_and_wait():
    async def _disarm(client: httpx.AsyncClient, timeout: float = 5.0) -> None:
        res = await client.post("/api/disarm")
        assert res.status_code == 200, f"DISARM failed: {res.status_code} {res.text}"
        assert await _wait_api_status(client, "armed", False, timeout), "never reported DISARMED"
    return _disarm


@pytest.fixture
async def client(base_url: str) -> AsyncGenerator[httpx.AsyncClient, None]:
    """Async HTTP client targeting the base_url."""
    async with httpx.AsyncClient(base_url=base_url, timeout=10.0) as ac:
        yield ac


@pytest.fixture(scope="session")
def ws_url(base_url: str) -> str:
    """Converts HTTP base_url to WebSocket ws_url."""
    if base_url.startswith("https://"):
        return "wss://" + base_url[len("https://"):]
    elif base_url.startswith("http://"):
        return "ws://" + base_url[len("http://"):]
    return f"ws://{base_url}"

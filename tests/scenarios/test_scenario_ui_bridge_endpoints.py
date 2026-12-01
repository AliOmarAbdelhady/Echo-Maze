"""
Scenario Test Suite for EchoMaze UI Bridge REST Endpoints & Error Handling
Path: tests/scenarios/test_scenario_ui_bridge_endpoints.py
Runs pure Python host-side using Starlette TestClient (no ROS / no docker needed).
"""

from unittest.mock import AsyncMock, patch
import httpx
import pytest
from starlette.testclient import TestClient

from echomaze_ui_bridge.server import app, state
from echomaze_ui_bridge.assistant_llm import rate_limiter


@pytest.fixture(autouse=True)
def reset_bridge_state():
    state.current_lease = None
    state.autonomy_decisions.clear()
    state.autonomy_last_decision = None
    state.source = "SIMULATION"
    rate_limiter.reset()
    yield
    state.current_lease = None
    state.autonomy_decisions.clear()
    state.autonomy_last_decision = None
    state.source = "SIMULATION"
    rate_limiter.reset()


@pytest.fixture
def client():
    return TestClient(app)


def test_status_endpoint(client):
    """GET /api/status returns valid schema and correct initial fields."""
    res = client.get("/api/status")
    assert res.status_code == 200
    data = res.json()
    assert "source" in data
    assert "connected" in data
    assert "armed" in data
    assert "robot_state" in data
    assert "pwm_l" in data
    assert "pwm_r" in data
    assert "pwm_source" in data
    assert "manual_blocked" in data


def test_mode_endpoint_validation(client):
    """POST /api/mode handles valid, invalid, and missing fields."""
    # Valid
    res = client.post("/api/mode", json={"source": "REAL_HARDWARE", "port": "/dev/ttyUSB0"})
    assert res.status_code == 200
    assert res.json().get("source") == "REAL_HARDWARE"
    assert res.json().get("port") == "/dev/ttyUSB0"

    # Missing source -> 400
    res_missing = client.post("/api/mode", json={"port": "/dev/ttyUSB0"})
    assert res_missing.status_code == 400

    # Malformed payload -> 400
    res_malformed = client.post("/api/mode", content="not json", headers={"Content-Type": "application/json"})
    assert res_malformed.status_code == 400


def test_teleop_lease_lifecycle_and_contention(client):
    """POST /api/teleop/acquire and release enforce arbitration and mutual exclusion."""
    # 1. Acquire lease for client A
    res_a = client.post("/api/teleop/acquire", json={"client_id": "client_A", "duration_ms": 2000})
    assert res_a.status_code == 200
    data_a = res_a.json()
    assert data_a["granted"] is True
    assert data_a["current_owner"] == "client_A"
    assert data_a["lease"]["client_id"] == "client_A"

    # 2. Client B contends while A's lease is active -> 409 Conflict
    res_b = client.post("/api/teleop/acquire", json={"client_id": "client_B", "duration_ms": 2000})
    assert res_b.status_code == 409
    data_b = res_b.json()
    assert data_b["granted"] is False
    assert data_b["current_owner"] == "client_A"

    # 3. Client A releases lease
    res_rel = client.post("/api/teleop/release", json={"client_id": "client_A"})
    assert res_rel.status_code == 200
    assert res_rel.json().get("status") == "OK"

    # 4. Now Client B can acquire
    res_b2 = client.post("/api/teleop/acquire", json={"client_id": "client_B", "duration_ms": 2000})
    assert res_b2.status_code == 200
    assert res_b2.json()["granted"] is True
    assert res_b2.json()["current_owner"] == "client_B"


def test_teleop_input_boundary_validation(client):
    """POST /ws/teleop validates input bounds on ttl_ms and velocity types."""
    # Valid command
    res_ok = client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.5, "ttl_ms": 300})
    assert res_ok.status_code == 200
    assert res_ok.json().get("status") == "OK"

    # Boundary ttl_ms < 1 -> 400
    res_low = client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.5, "ttl_ms": 0})
    assert res_low.status_code == 400

    # Boundary ttl_ms > 5000 -> 400
    res_high = client.post("/ws/teleop", json={"vx": 0.2, "wz": 0.5, "ttl_ms": 6000})
    assert res_high.status_code == 400

    # Missing vx -> 400
    res_missing = client.post("/ws/teleop", json={"wz": 0.5})
    assert res_missing.status_code == 400


def test_assistant_no_api_key(client, monkeypatch):
    """POST /api/assistant/ask without Groq API key reports unavailable without error."""
    monkeypatch.delenv("GROQ_API_KEY", raising=False)
    with patch("echomaze_ui_bridge.assistant_llm.load_api_key", return_value=(None, "")):
        res = client.post("/api/assistant/ask", json={"question": "Where is the robot?"})
        assert res.status_code == 200
        data = res.json()
        assert data["source"] == "unavailable"
        assert "Groq key" in data["reply"]


def test_assistant_oversized_question(client):
    """POST /api/assistant/ask rejects questions exceeding 1000 characters with 400."""
    huge_question = "A" * 1005
    res = client.post("/api/assistant/ask", json={"question": huge_question})
    assert res.status_code == 400


def test_assistant_groq_429_rate_limit(client):
    """POST /api/assistant/ask handles upstream 429 rate limit gracefully with fallback source."""
    mock_resp = httpx.Response(status_code=429, json={"error": "Rate limit exceeded"})

    with patch("echomaze_ui_bridge.assistant_llm.load_api_key", return_value=("fake_test_key", "groq")):
        with patch("echomaze_ui_bridge.assistant_llm.get_http_client") as mock_client_factory:
            mock_http = AsyncMock()
            mock_http.get = AsyncMock(return_value=httpx.Response(200, json={"data": [{"id": "llama-3.3-70b-versatile"}]}))
            mock_http.post = AsyncMock(return_value=mock_resp)
            mock_client_factory.return_value = mock_http

            res = client.post("/api/assistant/ask", json={"question": "What is the battery level?"})
            assert res.status_code == 200
            data = res.json()
            assert data["source"] == "fallback"
            assert "busy" in data["reply"].lower() or "limit" in data["reply"].lower()


def test_assistant_groq_timeout(client):
    """POST /api/assistant/ask handles upstream timeout gracefully with fallback source."""
    with patch("echomaze_ui_bridge.assistant_llm.load_api_key", return_value=("fake_test_key", "groq")):
        with patch("echomaze_ui_bridge.assistant_llm.get_http_client") as mock_client_factory:
            mock_http = AsyncMock()
            mock_http.get = AsyncMock(return_value=httpx.Response(200, json={"data": [{"id": "llama-3.3-70b-versatile"}]}))
            mock_http.post = AsyncMock(side_effect=httpx.TimeoutException("Timeout connecting to Groq"))
            mock_client_factory.return_value = mock_http

            res = client.post("/api/assistant/ask", json={"question": "Where are you heading?"})
            assert res.status_code == 200
            data = res.json()
            assert data["source"] == "fallback"
            assert any(phrase in data["reply"].lower() for phrase in ("timed out", "too long", "busy"))


def test_autonomy_decisions_snapshot(client):
    """GET /api/autonomy returns recent autonomy decisions list."""
    state.autonomy_decisions.clear()
    state.autonomy_decisions.extend([
        {"timestamp": 12345.0, "decision": "TURN_L90", "why": "frontier on left"},
        {"timestamp": 12346.0, "decision": "FWD_CELL", "why": "open corridor ahead"},
    ])
    state.autonomy_last_decision = "FWD_CELL"
    res = client.get("/api/autonomy")
    assert res.status_code == 200
    data = res.json()
    assert "decisions" in data
    assert len(data["decisions"]) == 2
    assert data["decisions"][0]["decision"] == "TURN_L90"
    assert data["last_decision"] == "FWD_CELL"

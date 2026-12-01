"""Backend contract: POST /api/assistant/turn, /api/assistant/confirm,
GET /api/assistant/state, the agent field on /ws/maze, and the untouched
legacy /api/assistant/ask. Fake brain node, fake LLM injected by monkeypatching
assistant_llm.chat_with_tools."""
import asyncio
import json
import uuid

import pytest
from fastapi.testclient import TestClient

from echomaze_ui_bridge import server
from echomaze_ui_bridge.server import app
from echomaze_ui_bridge import assistant_agent
from echomaze_ui_bridge.assistant_llm import ToolsUnsupportedError


class _Fut:
    def __init__(self, success=True, message="ok"):
        self._r = type("R", (), {"success": success, "message": message})()

    def done(self):
        return True

    def result(self):
        return self._r


class FakeBrain:
    def __init__(self):
        self.motions, self.autonomy_calls, self.wheels = [], [], []
        self.estops = self.disarms = self.arms = 0

    def call_agent_motion(self, prim, param):
        self.motions.append((prim, param))
        return _Fut(True, "ok")

    def call_autonomy(self, mode, row, col):
        self.autonomy_calls.append((mode, row, col))
        return _Fut(True, f"{mode} started")

    def call_cmd_wheels(self, l, r, ttl):
        self.wheels.append((l, r, ttl))
        return True

    def call_estop(self):
        self.estops += 1
        return _Fut()

    def call_disarm(self):
        self.disarms += 1
        return _Fut()

    def call_arm(self):
        self.arms += 1
        return _Fut(True, "ARMED")

    def get_logger(self):
        import logging
        return logging.getLogger("fake")


@pytest.fixture
def client():
    server.state.ros_node = FakeBrain()
    server.state.armed = True
    server.state.robot_state = "ARMED"
    server.state.autonomy_mode, server.state.autonomy_stage = "MANUAL", "IDLE"
    server.state.autonomy_goal = None
    server.state.autonomy_scan = None
    server.state.current_lease = None
    server.state.maze_rows = server.state.maze_cols = 4
    server.state.pose_row, server.state.pose_col, server.state.pose_heading = 1, 1, 0
    server.state.pose_known, server.state.pose_provisional = True, False
    server.state.front_range_mm = 350
    server.state.pwm_l = server.state.pwm_r = 0
    with TestClient(app) as c:
        yield c
    server.state.ros_node = None
    server.state.maze_rows = server.state.maze_cols = 8


def cid():
    return f"contract_{uuid.uuid4().hex[:8]}"


def test_turn_stop_contract(client):
    r = client.post("/api/assistant/turn", json={"text": "stop", "client_id": cid()})
    assert r.status_code == 200, r.text
    body = r.json()
    assert body["source"] == "fastpath"
    assert body["actions"][0]["tool"] == "stop"
    assert body["agent"]["messages"]                    # session snapshot included
    assert (0, 0, 0) in server.state.ros_node.wheels    # wheels zeroed


def test_turn_arabic_stop_contract(client):
    r = client.post("/api/assistant/turn", json={"text": "طوارئ", "locale": "ar-EG", "client_id": cid()})
    assert r.status_code == 200
    assert r.json()["source"] == "fastpath"
    assert server.state.ros_node.estops == 1


def test_turn_forward_contract(client):
    client_id = cid()
    r = client.post("/api/assistant/turn", json={"text": "go forward 2", "client_id": client_id})
    assert r.status_code == 200
    body = r.json()
    assert body["source"] == "grammar"
    assert body["actions"][0]["tool"] == "move_forward"
    assert server.state.ros_node.motions == [(1, 2)]


def test_turn_back_refusal_contract(client):
    server.state.pose_row, server.state.pose_heading = 0, 0     # border behind
    r = client.post("/api/assistant/turn", json={"text": "go back", "client_id": cid()})
    assert r.status_code == 200
    body = r.json()
    assert body["actions"][0]["result"] == "refused"
    assert "turn 180" in body["reply"].lower()
    assert server.state.ros_node.motions == []


def test_turn_llm_contract(client, monkeypatch):
    async def fake_chat(messages, locale=None, tools=None):
        assert tools and tools[0]["function"]["name"] == "get_status"
        return {"choice": {"message": {"content": "All good."}}, "model": "fake-model"}

    monkeypatch.setattr("echomaze_ui_bridge.assistant_llm.chat_with_tools", fake_chat)
    r = client.post("/api/assistant/turn", json={"text": "summarize the scene", "client_id": cid()})
    assert r.status_code == 200
    body = r.json()
    assert body["source"] == "llm" and body["model"] == "fake-model"


def test_confirm_rejects_bad_decision(client):
    r = client.post("/api/assistant/confirm", json={"decision": "maybe", "client_id": cid()})
    assert r.status_code == 400


def test_confirm_arm_flow_contract(client):
    server.state.armed = False
    server.state.robot_state = "DISARMED"
    client_id = cid()
    r = client.post("/api/assistant/turn", json={"text": "forward", "client_id": client_id})
    assert r.json()["agent"]["pending_arm"] is True
    r2 = client.post("/api/assistant/confirm", json={"decision": "confirm", "client_id": client_id})
    assert r2.status_code == 200
    assert r2.json()["actions"][0]["tool"] == "arm"
    assert server.state.ros_node.arms == 1


def test_state_endpoint_contract(client):
    client.post("/api/assistant/turn", json={"text": "where am i", "client_id": "state_probe"})
    r = client.get("/api/assistant/state")
    assert r.status_code == 200
    assert "state_probe" in r.json()["sessions"]


def test_ws_maze_frame_carries_agent_field(client):
    with client.websocket_connect("/ws/maze") as ws:
        frame = json.loads(ws.receive_text())
    assert "agent" in frame and "clients" in frame["agent"]


def test_legacy_ask_endpoint_still_works(client, monkeypatch):
    async def fake_ask(question, locale, state, client_ip):
        return {"reply": "legacy ok", "source": "llm", "model": "m"}

    monkeypatch.setattr(server, "ask_assistant", fake_ask)
    r = client.post("/api/assistant/ask", json={"question": "hello"})
    assert r.status_code == 200 and r.json()["reply"] == "legacy ok"


def test_turn_validates_payload(client):
    r = client.post("/api/assistant/turn", json={"text": "x" * 2000})
    assert r.status_code == 422 or r.status_code == 400


def test_agent_logged_lines_present(client, caplog, monkeypatch):
    import logging
    # In the ROS image pytest loads launch.logging, whose logger class sets propagate=False on every logger
    # created after it; caplog captures through the root logger, so restore propagation for this one.
    monkeypatch.setattr(logging.getLogger("echomaze_ui_bridge.assistant_agent"), "propagate", True)
    with caplog.at_level(logging.INFO, logger="echomaze_ui_bridge.assistant_agent"):
        client.post("/api/assistant/turn", json={"text": "go forward 1", "client_id": cid()})
    joined = "\n".join(rec.getMessage() for rec in caplog.records)
    assert "[AGENT] tool=move_forward" in joined
    assert "GROQ" not in joined and "api_key" not in joined.lower()

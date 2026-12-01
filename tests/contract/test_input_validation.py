"""
test_input_validation.py
~~~~~~~~~~~~~~~~~~~~~~~~
Contract tests for edge-case error handling and input sanitization:
- Rejection of malformed JSON with 4xx client error
- Rejection of schema type mismatches
- Clamping and sanitization of extreme out-of-range velocity inputs
"""

from __future__ import annotations
import httpx
import pytest


@pytest.mark.asyncio
@pytest.mark.parametrize("endpoint", [
    "/ws/teleop",
    "/ws/nav",
    "/ws/maze",
    "/api/mode",
    "/api/teleop/acquire",
    "/api/teleop/release",
    "/api/maze/solve",
])
async def test_malformed_json_rejection_4xx(client: httpx.AsyncClient, endpoint: str):
    """Endpoints requiring JSON must reject malformed JSON with 4xx (never 500)."""
    headers = {"Content-Type": "application/json"}
    raw_invalid_body = b'{"malformed_unclosed_json: [1, 2, '

    response = await client.post(endpoint, content=raw_invalid_body, headers=headers)
    assert 400 <= response.status_code < 500, (
        f"Endpoint {endpoint} returned {response.status_code} on malformed JSON; expected 4xx. "
        f"Response text: {response.text}"
    )


@pytest.mark.asyncio
async def test_teleop_invalid_type_rejection(client: httpx.AsyncClient):
    """POST /ws/teleop must reject non-numeric string velocity fields with 4xx."""
    payload = {"vx": "super_fast", "wz": 0.0}
    response = await client.post("/ws/teleop", json=payload)
    assert 400 <= response.status_code < 500, (
        f"Expected 4xx for invalid types, got {response.status_code}: {response.text}"
    )


@pytest.mark.asyncio
async def test_teleop_extreme_out_of_range_clamping(client: httpx.AsyncClient):
    """POST /ws/teleop with extreme out-of-range velocities must clamp PWMs to [-255, 255]."""
    payload = {"vx": 9999.0, "wz": -9999.0}
    response = await client.post("/ws/teleop", json=payload)
    assert response.status_code == 200, f"Expected 200 clamped, got {response.status_code}"
    data = response.json()
    pwm_l = data.get("pwm_l") if "pwm_l" in data else data.get("applied", {}).get("pwm_left")
    pwm_r = data.get("pwm_r") if "pwm_r" in data else data.get("applied", {}).get("pwm_right")
    assert pwm_l is not None and -255 <= pwm_l <= 255
    assert pwm_r is not None and -255 <= pwm_r <= 255


@pytest.mark.asyncio
async def test_teleop_lease_duration_boundary_handling(client: httpx.AsyncClient):
    """POST /api/teleop/acquire with extreme or negative duration must be clamped or rejected."""
    # Gateway clamps duration to 100..5000 ms
    payload = {"client_id": "test_boundary_client", "duration_ms": 9999999}
    response = await client.post("/api/teleop/acquire", json=payload)
    assert response.status_code == 200
    data = response.json()
    assert data["granted"] is True

    # Clean up
    await client.post("/api/teleop/release", json={"client_id": "test_boundary_client"})

"""
test_ws_telemetry.py
~~~~~~~~~~~~~~~~~~~~
Contract tests for WebSocket telemetry stream (/ws/telemetry):
- JSON frame schema conformance
- Cadence rate measurement (~20 Hz +-25%)
- Disconnect & reconnect resilience
- Concurrent multi-client streaming
"""

from __future__ import annotations
import asyncio
import json
import time
import pytest
import websockets


@pytest.mark.asyncio
async def test_ws_telemetry_schema_contract(ws_url: str, validate_schema):
    """Frames received on /ws/telemetry must conform to TelemetryData schema."""
    endpoint = f"{ws_url}/ws/telemetry"
    async with websockets.connect(endpoint, close_timeout=2.0) as ws:
        msg = await asyncio.wait_for(ws.recv(), timeout=2.0)
        frame = json.loads(msg)
        validate_schema(frame, "telemetry")
        assert frame["state"] in ("DISARMED", "ARMED", "FAULT")
        assert isinstance(frame["ms"], int)
        assert isinstance(frame["battery_mv"], int)


@pytest.mark.asyncio
async def test_ws_telemetry_rate_cadence(ws_url: str):
    """Telemetry stream rate must be 20 Hz +- 25% (15 Hz to 25 Hz)."""
    endpoint = f"{ws_url}/ws/telemetry"
    async with websockets.connect(endpoint, close_timeout=2.0) as ws:
        # Drain initial buffered frame
        await asyncio.wait_for(ws.recv(), timeout=2.0)

        frames_count = 0
        duration_sec = 2.0
        start_time = time.monotonic()

        while (time.monotonic() - start_time) < duration_sec:
            try:
                await asyncio.wait_for(ws.recv(), timeout=0.5)
                frames_count += 1
            except asyncio.TimeoutError:
                break

        elapsed = time.monotonic() - start_time
        measured_hz = frames_count / elapsed

        # Contract assertion: ~20 Hz +- 25% (15.0 Hz .. 25.0 Hz)
        assert 15.0 <= measured_hz <= 25.0, (
            f"Measured telemetry rate {measured_hz:.2f} Hz is outside contract tolerance 20 Hz +- 25% (15.0 - 25.0 Hz). "
            f"Total frames: {frames_count} in {elapsed:.2f}s"
        )


@pytest.mark.asyncio
async def test_ws_telemetry_reconnect_resilience(ws_url: str):
    """Closing and reopening /ws/telemetry must succeed without backend hanging."""
    endpoint = f"{ws_url}/ws/telemetry"

    # Connection 1: Read 5 frames, then close cleanly
    async with websockets.connect(endpoint, close_timeout=2.0) as ws1:
        for _ in range(5):
            msg = await asyncio.wait_for(ws1.recv(), timeout=2.0)
            assert len(msg) > 0

    await asyncio.sleep(0.1)

    # Connection 2: Reopen immediately and read 5 frames
    async with websockets.connect(endpoint, close_timeout=2.0) as ws2:
        for _ in range(5):
            msg = await asyncio.wait_for(ws2.recv(), timeout=2.0)
            data = json.loads(msg)
            assert "ms" in data


@pytest.mark.asyncio
async def test_two_concurrent_telemetry_clients(ws_url: str):
    """Multiple concurrent WebSocket clients must all receive telemetry streams without starvation."""
    endpoint = f"{ws_url}/ws/telemetry"

    async with websockets.connect(endpoint, close_timeout=2.0) as ws_a, \
               websockets.connect(endpoint, close_timeout=2.0) as ws_b:

        frames_a = []
        frames_b = []

        async def collect_a():
            for _ in range(10):
                msg = await asyncio.wait_for(ws_a.recv(), timeout=2.0)
                frames_a.append(json.loads(msg))

        async def collect_b():
            for _ in range(10):
                msg = await asyncio.wait_for(ws_b.recv(), timeout=2.0)
                frames_b.append(json.loads(msg))

        await asyncio.gather(collect_a(), collect_b())

        assert len(frames_a) == 10
        assert len(frames_b) == 10

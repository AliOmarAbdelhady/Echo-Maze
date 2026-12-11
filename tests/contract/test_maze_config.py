"""GET/POST /api/maze/config: the owner's maze size and cell size reach the brain (/brain/configure)."""
from __future__ import annotations
import httpx
import pytest

DEFAULT = {"rows": 8, "cols": 8, "inner_mm": 350, "wall_mm": 15}


@pytest.mark.asyncio
async def test_maze_config_round_trip_reaches_the_brain(client: httpx.AsyncClient):
    try:
        r = await client.post("/api/maze/config", json={"rows": 4, "cols": 6, "inner_mm": 420, "wall_mm": 18})
        assert r.status_code == 200, r.text
        assert r.json()["pitch_mm"] == pytest.approx(438)
        got = (await client.get("/api/maze/config")).json()
        assert (got["rows"], got["cols"], got["inner_mm"], got["wall_mm"]) == (4, 6, 420, 18)
    finally:
        assert (await client.post("/api/maze/config", json=DEFAULT)).status_code == 200


@pytest.mark.asyncio
@pytest.mark.parametrize("body", [
    {"rows": 1, "cols": 4, "inner_mm": 350, "wall_mm": 15},
    {"rows": 4, "cols": 4, "inner_mm": 200, "wall_mm": 15},
    {"rows": 4, "cols": 4, "inner_mm": 350, "wall_mm": 90},
])
async def test_maze_config_out_of_range_is_400(client: httpx.AsyncClient, body):
    r = await client.post("/api/maze/config", json=body)
    assert r.status_code == 400 and r.json()["detail"]
    assert (await client.get("/api/maze/config")).json()["rows"] == 8

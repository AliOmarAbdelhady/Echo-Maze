"""
test_rest_map_heatmap.py
~~~~~~~~~~~~~~~~~~~~~~~~
Contract tests for SLAM Map, Wavefront Heatmap, and Maze Solver endpoints:
- GET  /api/map
- GET  /api/maze/heatmap
- POST /api/maze/solve
"""

from __future__ import annotations
import httpx
import pytest


@pytest.mark.asyncio
async def test_get_map_contract(client: httpx.AsyncClient, validate_schema):
    """GET /api/map must return 200 OK and match OccupancyGridData schema."""
    response = await client.get("/api/map")
    assert response.status_code == 200, f"Expected 200, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "map")
    assert data["width"] > 0
    assert data["height"] > 0
    assert len(data["data"]) == data["width"] * data["height"]


@pytest.mark.asyncio
async def test_get_maze_heatmap_contract(client: httpx.AsyncClient, validate_schema):
    """GET /api/maze/heatmap must return 200 OK and match HeatmapData schema."""
    response = await client.get("/api/maze/heatmap")
    assert response.status_code == 200, f"Expected 200, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "heatmap")
    assert data["width"] > 0
    assert data["height"] > 0
    assert len(data["data"]) == data["width"] * data["height"]
    assert "max_potential" in data


@pytest.mark.asyncio
async def test_post_maze_solve_contract(client: httpx.AsyncClient, validate_schema):
    """POST /api/maze/solve must return 200 OK and match PathSolution schema."""
    payload = {
        "start": {"x": 0.0, "y": 0.0},
        "goal": {"x": 1.0, "y": 1.0},
        "algorithm": "WAVEFRONT"
    }
    response = await client.post("/api/maze/solve", json=payload)
    assert response.status_code == 200, f"Expected 200, got {response.status_code}: {response.text}"
    data = response.json()
    validate_schema(data, "path_solution")
    assert data["status"] in ("SOLVED", "FRONTIER_FOUND", "NO_PATH")
    assert isinstance(data["path_world"], list)

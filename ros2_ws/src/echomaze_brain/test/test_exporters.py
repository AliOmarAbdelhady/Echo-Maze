import json
from pathlib import Path
import pytest
import jsonschema

from echomaze_brain.core.types import GoalConfig
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.explorer import Explorer
from echomaze_brain.core.exporters import export_occupancy_grid, export_maze_state_update
from echomaze_brain.core.maze_generator import generate_perfect_maze

SCHEMAS_DIR = Path(__file__).resolve().parents[4] / "tests" / "contract" / "schemas"


def test_occupancy_grid_exporter():
    m = generate_perfect_maze(4, 4, seed=123)
    grid_dict = export_occupancy_grid(m, resolution=0.05, cell_size_m=0.20, wall_thickness_m=0.02)

    assert grid_dict["width"] > 0
    assert grid_dict["height"] > 0
    assert grid_dict["resolution"] == 0.05
    assert len(grid_dict["data"]) == grid_dict["width"] * grid_dict["height"]
    assert grid_dict["stats"]["total_cells"] == len(grid_dict["data"])

    # Validate against contract schema if schema exists
    schema_file = SCHEMAS_DIR / "map.json"
    if schema_file.exists():
        schema = json.loads(schema_file.read_text())
        jsonschema.validate(grid_dict, schema)


def test_maze_state_update_exporter():
    m = generate_perfect_maze(4, 4, seed=123)
    goal = GoalConfig.center_2x2(4, 4)
    explorer = Explorer(m, goal)

    update = export_maze_state_update(explorer, algorithm="MICROMOUSE")
    assert update["algorithm"] == "MICROMOUSE"
    assert update["state"] == explorer.status.value
    assert isinstance(update["explored_percent"], float)

    schema_file = SCHEMAS_DIR / "maze_update.json"
    if schema_file.exists():
        schema = json.loads(schema_file.read_text())
        jsonschema.validate(update, schema)

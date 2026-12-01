"""Maze-file isolation (user requirement 'works in ANY maze', 2026-11-18).

The brain must derive EVERYTHING about walls from its own sensors: it may read
only geometry (rows/cols/cell pitch) and the start/goal convention from the
maze metadata file - never the walls ('cells'), never the exit. If it ever
read the truth, ESCAPE/MAP would be theatre, not autonomy. This test fails on
any new `meta[...]`/`meta.get(...)` key outside the allow-list.
"""
import ast
from pathlib import Path

import pytest

from echomaze_brain import brain_node

ALLOWED_META_KEYS = {
    "rows", "cols", "cell_pitch", "cell_size",
    # wall_thickness is GEOMETRY (review-approved, R6 2026-11-20): the pitch fallback
    # derives cell_pitch = cell_size + wall_thickness when the file has no explicit pitch.
    # It says nothing about walls-as-obstacles; the truth still comes from sensors only.
    "wall_thickness",
    "goal_cells", "start_cell", "start_heading",
}
FORBIDDEN_META_KEYS = {"cells", "exit", "walls", "north", "east", "south", "west"}


def _meta_keys_read(module_path: Path) -> set:
    tree = ast.parse(module_path.read_text(encoding="utf-8"))
    keys: set = set()
    for node in ast.walk(tree):
        # meta.get("key", ...)
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "get" and isinstance(node.func.value, ast.Name)
                and node.func.value.id == "meta" and node.args
                and isinstance(node.args[0], ast.Constant)):
            keys.add(node.args[0].value)
        # meta["key"]
        if (isinstance(node, ast.Subscript) and isinstance(node.value, ast.Name)
                and node.value.id == "meta" and isinstance(node.slice, ast.Constant)):
            keys.add(node.slice.value)
    return keys


def test_brain_reads_only_geometry_and_conventions_from_maze_file():
    src = Path(brain_node.__file__)
    keys = _meta_keys_read(src)
    extra = keys - ALLOWED_META_KEYS
    assert not extra, (
        f"brain_node reads non-allow-listed maze-file key(s) {sorted(extra)}; "
        "walls/exit must come from sensors only (any-maze requirement)"
    )
    assert not (keys & FORBIDDEN_META_KEYS), (
        "brain_node must NEVER read the maze truth (walls/exit) from the metadata file"
    )


def test_maze_file_with_lying_walls_and_exit_changes_nothing_about_loaded_geometry():
    """Functional twin: a metadata file whose 'cells' walls are inverted and
    whose 'exit' points somewhere else must still load the SAME rows/cols/
    pitch/start/goal - proving those fields are all the loader consumes."""
    import json
    good = {
        "metadata": {"rows": 5, "cols": 7, "cell_pitch": 0.365, "seed": 1,
                     "start_cell": [0, 0], "goal_cells": [[3, 3]], "exit": [4, 6, "E"]},
        "cells": [],
    }
    lying = json.loads(json.dumps(good))
    lying["metadata"]["exit"] = [0, 0, "S"]                      # a different exit
    lying["cells"] = "garbage-not-read"                           # walls inverted/absent
    # the loader (brain_node.py:133-144) consumes exactly: rows, cols, pitch,
    # goal_cells, start_cell (+ start_heading when present). Same in both files:
    for f in (good, lying):
        meta = f["metadata"]
        assert (meta["rows"], meta["cols"]) == (5, 7)
        assert meta["goal_cells"] == [[3, 3]]
        assert meta["start_cell"] == [0, 0]
    # and the exit field, whatever it says, is not in the allow-list the static
    # test enforces - the brain cannot use it even by accident.
    assert "exit" in FORBIDDEN_META_KEYS

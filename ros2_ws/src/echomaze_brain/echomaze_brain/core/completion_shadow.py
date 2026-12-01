"""
echomaze_brain.core.completion_shadow
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Smart Core V2, layer L2a: the maze-completion prior, SHADOW only.

P(open) for every UNKNOWN internal edge of the partially scanned map, from the offline-trained model
``ml/completion/models/completion_v1*.json`` and its pure-Python evaluator (``ml/completion/
completion_eval.py``, the same file that built the training features). The result is LOGGED and published
as advice; nothing reads it back. Safety envelope:

* the model never writes a map edge: it is handed a COPY of the map, so even a bug in it cannot;
* it never gates motion: it runs on no control path and nothing branches on its output;
* it never touches E-STOP / STOP / DISARM.

The module holds no logger and never raises at the control loop: loading reports a status line, and a
model that is missing or unreadable is reported once and leaves the shadow off. Pure Python: the standard
library and the brain's own types. No ROS.
"""

from __future__ import annotations

import glob
import importlib.util
import os
import re
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

from .maze_map import MazeMap
from .repo_paths import repo_path
from .types import Direction, WallState
from .why_feed import action_direction



DEFAULT_MODEL = repo_path("ml", "completion", "models", "completion_v1*.json")
DEFAULT_EVALUATOR = repo_path("ml", "completion", "completion_eval.py")
MODEL_SCHEMA = "completion_prior.v1"          # completion_eval.MODEL_SCHEMA
LOG_TAG = "[ML] completion shadow:"
LIKELY_P = 0.5                               # an edge the model would bet on opening

# The evaluator keys an edge by its lower cell and "N", or its left cell and "E".
_EDGE_KEY = {
    Direction.NORTH: (0, 0, "N"),
    Direction.SOUTH: (-1, 0, "N"),
    Direction.EAST: (0, 0, "E"),
    Direction.WEST: (0, -1, "E"),
}


def _version_key(path: str) -> Tuple:
    """Sort key that orders ``completion_v2`` before ``completion_v10``: text runs and number runs apart."""
    return tuple((1, int(part)) if part.isdigit() else (0, part.lower()) for part in re.split(r"(\d+)", path))


def evaluator_for(model_path: str) -> str:
    """The evaluator that ships beside the model: ``ml/completion/models/<model>.json`` ->
    ``ml/completion/completion_eval.py``."""
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(model_path))), "completion_eval.py")


def _endpoints(r: int, c: int, label: str) -> Tuple[Tuple[int, int], Tuple[int, int]]:
    """The two cells of the evaluator's edge key ``(r, c, "N" | "E")``."""
    return ((r, c), (r + 1, c)) if label == "N" else ((r, c), (r, c + 1))


class CompletionShadow:
    """A loaded prior and the evaluator that scores with it. ``evaluate`` is the only method the brain calls."""

    def __init__(self, evaluator: Any, prior: Any, model_path: str):
        self._evaluator = evaluator
        self._prior = prior
        self.model_path = model_path
        self.model_name = os.path.basename(model_path)
        self.num_trees = int(getattr(prior, "num_trees", 0))
        self.calibration = str(getattr(prior, "calibration_type", ""))

    # --- loading -----------------------------------------------------------------------------------
    @classmethod
    def load(cls, model_pattern: str = DEFAULT_MODEL, eval_path: Optional[str] = None
             ) -> Tuple[Optional["CompletionShadow"], str]:
        """-> (shadow | None, one status line). Never raises: a failure is a status line and a None."""
        model_path = cls._resolve_model(model_pattern)
        if model_path is None:
            return None, f"no model found for {model_pattern}; shadow off"
        evaluator_path = eval_path or evaluator_for(model_path)
        if not os.path.isfile(evaluator_path):
            return None, f"evaluator {evaluator_path} is missing; shadow off"
        try:
            module = cls._import(evaluator_path)
            if getattr(module, "MODEL_SCHEMA", None) != MODEL_SCHEMA or not hasattr(module, "CompletionPrior"):
                raise ValueError(f"{os.path.basename(evaluator_path)} is not a {MODEL_SCHEMA} evaluator")
            prior = module.CompletionPrior.from_json(model_path)
            if (getattr(prior, "metadata", {}) or {}).get("schema", MODEL_SCHEMA) != MODEL_SCHEMA:
                raise ValueError(f"{os.path.basename(model_path)} is not a {MODEL_SCHEMA} model")
        except Exception as exc:                      # noqa: BLE001 - a broken model must not stop the brain
            return None, f"cannot load {os.path.basename(model_path)} ({type(exc).__name__}: {exc}); shadow off"
        shadow = cls(module, prior, model_path)
        return shadow, (f"loaded {shadow.model_name} ({shadow.num_trees} trees, {shadow.calibration}; "
                        f"advisory only, weight 0: nothing reads it)")

    @staticmethod
    def _resolve_model(pattern: str) -> Optional[str]:
        """The newest model a (possibly wildcard) pattern names; a plain path is taken as it is."""
        if not pattern:
            return None
        if not any(ch in pattern for ch in "*?["):
            return pattern if os.path.isfile(pattern) else None
        matches = [path for path in glob.glob(pattern) if os.path.isfile(path)]
        return max(matches, key=_version_key) if matches else None

    @staticmethod
    def _import(path: str) -> Any:
        """The evaluator from its file path: ml/completion is not on the brain's import path."""
        name = f"echomaze_brain_completion_eval_{abs(hash(path))}"
        existing = sys.modules.get(name)
        if existing is not None and getattr(existing, "__file__", None) == path:
            return existing
        spec = importlib.util.spec_from_file_location(name, path)
        if spec is None or spec.loader is None:
            raise ImportError(f"cannot import {path}")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    # --- scoring -----------------------------------------------------------------------------------
    def evaluate(self, maze_map: MazeMap, pose: Any = None, action: Any = None) -> Dict[str, Any]:
        """Score every UNKNOWN internal edge of the map. Returns JSON types only; never raises.

        The model reads a COPY of the map. ``edge`` describes the edge ``action`` is about when that edge
        is UNKNOWN and internal (None otherwise: a known edge has nothing to predict, a border edge is
        looked for, not predicted).
        """
        started = time.perf_counter()
        snapshot = maze_map.copy()                  # the model cannot reach the live map
        context = self._evaluator.MapContext(snapshot)
        probabilities = self._prior.probabilities(snapshot, context)
        values = [p for p in probabilities.values() if p is not None]
        cells = snapshot.height * snapshot.width
        # A connected maze of C cells has C-1 open internal edges (a tree has exactly that many).
        tree_budget = cells - 1 - context.open_internal
        observed = lambda cell: context.open_deg[cell] + context.wall_deg[cell] > 0     # noqa: E731
        out: Dict[str, Any] = {
            "schema": "completion_shadow.v1",
            "advisory": True,                       # weight 0: logged and published, never acted on
            "model": self.model_name,
            "cells": cells,
            "unknown_internal_edges": len(probabilities),
            # Unknown edges with at least one endpoint the scan has already observed: where frontier scoring reads.
            "adjacent_to_observed": sum(
                1 for (r, c, label) in probabilities if any(observed(cell) for cell in _endpoints(r, c, label))),
            "expected_open": round(sum(values), 1),
            "tree_budget": tree_budget,
            "likely_open": sum(1 for p in values if p >= LIKELY_P),
            "edge": self._edge(snapshot, probabilities, pose, action),
        }
        out["elapsed_ms"] = round((time.perf_counter() - started) * 1000.0, 1)
        return out

    @staticmethod
    def _edge(snapshot: MazeMap, probabilities: Dict[Any, float], pose: Any, action: Any) -> Optional[Dict[str, Any]]:
        """The UNKNOWN internal edge ``action`` is about, with the model's P(open) for it."""
        if pose is None or action is None or not snapshot.is_inside(pose.r, pose.c):
            return None
        direction = action_direction(action, pose.heading)
        if direction is None or snapshot.get_wall_state(pose.r, pose.c, direction) != WallState.UNKNOWN:
            return None
        dr, dc = direction.delta
        if not snapshot.is_inside(pose.r + dr, pose.c + dc):
            return None            # a border edge: an exit is looked for, not predicted
        dr_key, dc_key, label = _EDGE_KEY[direction]
        p_open = probabilities.get((pose.r + dr_key, pose.c + dc_key, label))
        return {"cell": [pose.r, pose.c], "side": direction.label,
                "p_open": None if p_open is None else round(p_open, 3)}

    def summary_line(self, result: Dict[str, Any]) -> str:
        """The ``[ML] completion shadow: ...`` line for one result."""
        parts: List[str] = []
        edge = result.get("edge")
        if edge and edge.get("p_open") is not None:
            parts.append(f"edge ({edge['cell'][0]},{edge['cell'][1]},{edge['side']}) is UNKNOWN, "
                         f"model p(open)={edge['p_open']:.2f}")
        parts.append(
            f"{result['unknown_internal_edges']} unknown internal edges ({result['adjacent_to_observed']} touch an "
            f"observed cell); the model expects {result['expected_open']} to open, a tree maze leaves "
            f"{result['tree_budget']}; {result['likely_open']} at p >= {LIKELY_P:.1f}; "
            f"{result['elapsed_ms']:.0f} ms (advisory, weight 0: nothing reads it)")
        return f"{LOG_TAG} {'; '.join(parts)}"

    def __repr__(self) -> str:
        return f"CompletionShadow({self.model_name!r}, {self.num_trees} trees)"


__all__ = ["DEFAULT_EVALUATOR", "DEFAULT_MODEL", "LOG_TAG", "LIKELY_P", "MODEL_SCHEMA", "CompletionShadow",
           "evaluator_for"]

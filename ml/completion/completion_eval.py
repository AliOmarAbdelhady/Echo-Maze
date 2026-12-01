#!/usr/bin/env python3
"""
EchoMaze Smart Core V2, layer L2a: maze-completion prior, P(open) for an UNKNOWN edge.

Pure Python: standard library and the brain's own ``MazeMap`` / ``WallState`` only. No numpy,
no LightGBM, no scikit-learn, no ROS. This one file is used BOTH to build the training set and
to run inference, so the features the model was trained on are exactly the features it scores.

    prior = CompletionPrior.from_json("ml/completion/models/completion_v1.json")
    prior.p_open(maze_map, r, c, Direction.NORTH)      # -> 0.87
    prior.probabilities(maze_map)                      # -> {(r, c, "N" | "E"): p, ...}

Safety envelope: the prior is advice. It never writes a map edge, never marks anything
confirmed, never gates motion. An unobserved edge stays UNKNOWN whatever the prior says.

It scores internal edges only (both cells inside the grid). An unobserved border edge is not
predicted: ``p_open`` returns ``BORDER_PRIOR`` for it, because an exit there is found by looking,
not by a model.
"""

from __future__ import annotations

import json
import math
from collections import deque
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.types import Direction, WallState

Edge = Tuple[int, int, str]
BORDER_PRIOR = 0.02
MODEL_SCHEMA = "completion_prior.v1"
_DIRS = (Direction.NORTH, Direction.EAST, Direction.SOUTH, Direction.WEST)
_BY_LABEL = {"N": Direction.NORTH, "E": Direction.EAST}

FEATURE_NAMES: Tuple[str, ...] = (
    # maze shape (normalised, so the model is not tied to one size)
    "rows_n", "cols_n", "cells_n", "known_border",
    # where the edge sits
    "border_dist_u", "border_dist_v", "center_dist_u", "center_dist_v", "is_vertical",
    # what is known about each endpoint (u = the better known one)
    "open_u", "wall_u", "unknown_u", "open_v", "wall_v", "unknown_v",
    "nb_wall_u", "nb_open_u", "nb_unknown_u", "nb_wall_v", "nb_open_v", "nb_unknown_v",
    "nb_known4_u", "nb_known4_v",
    # connectivity: would opening the edge close a loop?
    "same_comp", "comp_size_u", "comp_size_v", "comp_frac_max",
    # logical constraints (a cell must have a passage; a passage cannot make a second loop in a tree)
    "forced_open", "need_open_u", "need_open_v", "min_unknown", "max_unknown", "n_known_endpoints",
    # wall geometry: the edges in line with this one, and the ones it runs between
    "line_wall", "line_open", "line_unknown",
    "thru_open_min", "thru_open_max", "thru_wall_min", "thru_wall_max",
    # how far the scan has got
    "frac_known_edges", "frac_cells_touched", "frac_cells_known4", "budget", "open_frac_internal",
)
FEATURE_INDEX = {name: index for index, name in enumerate(FEATURE_NAMES)}


class MapContext:
    """Everything about one map state that the per-edge features need. Build once per map state."""

    def __init__(self, maze_map: MazeMap):
        self.rows, self.cols = maze_map.height, maze_map.width
        self.cells = self.rows * self.cols
        self.known_border = bool(getattr(maze_map, "known_border", True))
        states: Dict[Tuple[int, int], List[WallState]] = {
            (r, c): [maze_map.get_wall_state(r, c, d) for d in _DIRS]
            for r in range(self.rows) for c in range(self.cols)
        }
        self._states = states
        self.open_deg = {cell: sum(s == WallState.OPEN for s in v) for cell, v in states.items()}
        self.wall_deg = {cell: sum(s == WallState.WALL for s in v) for cell, v in states.items()}
        self.unknown_deg = {cell: sum(s == WallState.UNKNOWN for s in v) for cell, v in states.items()}
        self.fully_known = {cell: self.unknown_deg[cell] == 0 for cell in states}

        # Connected components over confirmed passages (a cell without one has no component).
        self.comp: Dict[Tuple[int, int], int] = {}
        self.comp_size: List[int] = []
        for start in sorted(states):
            if start in self.comp or self.open_deg[start] == 0:
                continue
            index = len(self.comp_size)
            size = 0
            queue = deque([start])
            self.comp[start] = index
            while queue:
                cell = queue.popleft()
                size += 1
                r, c = cell
                for direction, state in zip(_DIRS, states[cell]):
                    if state != WallState.OPEN:
                        continue
                    neighbour = (r + direction.delta[0], c + direction.delta[1])
                    if neighbour in states and neighbour not in self.comp:
                        self.comp[neighbour] = index
                        queue.append(neighbour)
            self.comp_size.append(size)

        # How far the scan has got.
        self.internal_edges = max(0, 2 * self.cells - self.rows - self.cols)
        self.open_internal = self.unknown_internal = 0
        for r in range(self.rows):
            for c in range(self.cols):
                if r + 1 < self.rows:
                    state = states[r, c][0]                 # NORTH
                    self.open_internal += state == WallState.OPEN
                    self.unknown_internal += state == WallState.UNKNOWN
                if c + 1 < self.cols:
                    state = states[r, c][1]                 # EAST
                    self.open_internal += state == WallState.OPEN
                    self.unknown_internal += state == WallState.UNKNOWN
        self.known_internal = self.internal_edges - self.unknown_internal
        self.cells_touched = sum(self.open_deg[x] + self.wall_deg[x] > 0 for x in states)
        self.cells_known4 = sum(self.fully_known.values())

    def state(self, r: int, c: int, direction: Direction) -> Optional[WallState]:
        """Edge state, or None when that edge does not exist (outside the grid)."""
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            return None
        return self._states[r, c][int(direction)]

    def component_size(self, cell: Tuple[int, int]) -> int:
        index = self.comp.get(cell)
        return self.comp_size[index] if index is not None else 0

    def unknown_internal_edges(self) -> List[Edge]:
        """Every internal UNKNOWN edge once, as ``(r, c, "N" | "E")`` from the lower / left cell."""
        out: List[Edge] = []
        for r in range(self.rows):
            for c in range(self.cols):
                if r + 1 < self.rows and self._states[r, c][0] == WallState.UNKNOWN:
                    out.append((r, c, "N"))
                if c + 1 < self.cols and self._states[r, c][1] == WallState.UNKNOWN:
                    out.append((r, c, "E"))
        return out


def _centre_distance(r: int, c: int, rows: int, cols: int) -> float:
    return max(abs(r - (rows - 1) / 2.0) / max(1.0, rows / 2.0),
               abs(c - (cols - 1) / 2.0) / max(1.0, cols / 2.0))


def _around(ctx: MapContext, cell: Tuple[int, int], values: Dict[Tuple[int, int], Any]) -> float:
    """Sum of ``values`` over the in-grid neighbours of ``cell``."""
    r, c = cell
    return float(sum(values[r + d.delta[0], c + d.delta[1]] for d in _DIRS
                     if 0 <= r + d.delta[0] < ctx.rows and 0 <= c + d.delta[1] < ctx.cols))


def _order_endpoints(ctx: MapContext, a: Tuple[int, int], b: Tuple[int, int]) -> Tuple[Tuple[int, int], Tuple[int, int]]:
    """``u`` = the better known endpoint; ties go to the one with more passages, then the lower cell."""
    def rank(cell: Tuple[int, int]) -> Tuple[int, int, int, int]:
        return ctx.open_deg[cell] + ctx.wall_deg[cell], ctx.open_deg[cell], -cell[0], -cell[1]
    return (a, b) if rank(a) >= rank(b) else (b, a)


def _constraints(ctx: MapContext, u: Tuple[int, int], v: Tuple[int, int]) -> Dict[str, Any]:
    comp_u, comp_v = ctx.comp.get(u), ctx.comp.get(v)
    return {
        "same_comp": comp_u is not None and comp_u == comp_v,
        # A cell with no passage yet and one edge left has to open that edge: the maze is connected.
        "forced_open": any(ctx.open_deg[x] == 0 and ctx.unknown_deg[x] == 1 for x in (u, v)),
        "budget": (ctx.cells - 1.0 - ctx.open_internal) / max(1.0, float(ctx.unknown_internal)),
    }


def edge_features(ctx: MapContext, r: int, c: int, direction: Direction) -> List[float]:
    """The feature vector of one internal UNKNOWN edge. No truth, nothing but the map."""
    dr, dc = direction.delta
    a, b = (r, c), (r + dr, c + dc)
    u, v = _order_endpoints(ctx, a, b)
    facts = _constraints(ctx, u, v)
    vertical = direction == Direction.EAST
    if vertical:                      # a is the left cell, b the right one
        line = [ctx.state(a[0] - 1, a[1], Direction.EAST), ctx.state(a[0] + 1, a[1], Direction.EAST)]
        sides = [[ctx.state(a[0], a[1], Direction.NORTH), ctx.state(b[0], b[1], Direction.NORTH)],
                 [ctx.state(a[0], a[1], Direction.SOUTH), ctx.state(b[0], b[1], Direction.SOUTH)]]
    else:                             # a is the lower cell, b the upper one
        line = [ctx.state(a[0], a[1] - 1, Direction.NORTH), ctx.state(a[0], a[1] + 1, Direction.NORTH)]
        sides = [[ctx.state(a[0], a[1], Direction.WEST), ctx.state(b[0], b[1], Direction.WEST)],
                 [ctx.state(a[0], a[1], Direction.EAST), ctx.state(b[0], b[1], Direction.EAST)]]
    open_counts = sorted(sum(s == WallState.OPEN for s in pair) for pair in sides)
    wall_counts = sorted(sum(s == WallState.WALL for s in pair) for pair in sides)
    cells = float(ctx.cells)
    return [
        ctx.rows / 16.0, ctx.cols / 16.0, cells / 256.0, float(ctx.known_border),
        min(u[0], ctx.rows - 1 - u[0], u[1], ctx.cols - 1 - u[1]),
        min(v[0], ctx.rows - 1 - v[0], v[1], ctx.cols - 1 - v[1]),
        _centre_distance(u[0], u[1], ctx.rows, ctx.cols),
        _centre_distance(v[0], v[1], ctx.rows, ctx.cols),
        float(vertical),
        float(ctx.open_deg[u]), float(ctx.wall_deg[u]), float(ctx.unknown_deg[u]),
        float(ctx.open_deg[v]), float(ctx.wall_deg[v]), float(ctx.unknown_deg[v]),
        _around(ctx, u, ctx.wall_deg), _around(ctx, u, ctx.open_deg), _around(ctx, u, ctx.unknown_deg),
        _around(ctx, v, ctx.wall_deg), _around(ctx, v, ctx.open_deg), _around(ctx, v, ctx.unknown_deg),
        _around(ctx, u, ctx.fully_known), _around(ctx, v, ctx.fully_known),
        float(facts["same_comp"]),
        float(ctx.component_size(u)), float(ctx.component_size(v)),
        (max(ctx.comp_size) / cells) if ctx.comp_size else 0.0,
        float(facts["forced_open"]),
        float(ctx.unknown_deg[u]) if ctx.open_deg[u] == 0 else 0.0,
        float(ctx.unknown_deg[v]) if ctx.open_deg[v] == 0 else 0.0,
        float(min(ctx.unknown_deg[u], ctx.unknown_deg[v])),
        float(max(ctx.unknown_deg[u], ctx.unknown_deg[v])),
        float((ctx.open_deg[u] + ctx.wall_deg[u]) > 0) + float((ctx.open_deg[v] + ctx.wall_deg[v]) > 0),
        float(sum(s == WallState.WALL for s in line)), float(sum(s == WallState.OPEN for s in line)),
        float(sum(s == WallState.UNKNOWN for s in line)),
        float(open_counts[0]), float(open_counts[1]), float(wall_counts[0]), float(wall_counts[1]),
        ctx.known_internal / max(1.0, float(ctx.internal_edges)),
        ctx.cells_touched / cells, ctx.cells_known4 / cells,
        max(-1.0, min(2.0, facts["budget"])),
        ctx.open_internal / max(1.0, float(ctx.internal_edges)),
    ]


def feature_rows(ctx: MapContext) -> Tuple[List[Edge], List[List[float]]]:
    """Keys and feature rows of every internal UNKNOWN edge, in the same order."""
    keys = ctx.unknown_internal_edges()
    return keys, [edge_features(ctx, r, c, _BY_LABEL[label]) for r, c, label in keys]


# --- the rules prior: what can be said without learning anything --------------------------------

RULES_DEFAULTS = {"p_forced": 0.97, "p_cycle": 0.04, "floor": 0.05, "ceiling": 0.90}


def rules_prior(ctx: MapContext, r: int, c: int, direction: Direction,
                p_forced: float = RULES_DEFAULTS["p_forced"], p_cycle: float = RULES_DEFAULTS["p_cycle"],
                floor: float = RULES_DEFAULTS["floor"], ceiling: float = RULES_DEFAULTS["ceiling"]) -> float:
    """A prior from three facts about orthogonal mazes.

    1. A cell with no passage yet and one edge left must open that edge (the maze is connected).
    2. An edge whose two cells are already joined by known passages would close a loop, which a
       tree maze does not have.
    3. Otherwise: the share of the unknown edges that still have to open for the maze to span its
       cells, ``budget`` = (cells - 1 - known passages) / unknown edges.
    """
    dr, dc = direction.delta
    u, v = _order_endpoints(ctx, (r, c), (r + dr, c + dc))
    facts = _constraints(ctx, u, v)
    if facts["forced_open"]:
        return p_forced
    if facts["same_comp"]:
        return p_cycle
    return max(floor, min(ceiling, facts["budget"]))


def uniform_prior() -> float:
    """The "UNKNOWN means 0.5" prior."""
    return 0.5


# --- the learned prior ------------------------------------------------------------------------

Prior = Union["CompletionPrior", str]


class CompletionPrior:
    """LightGBM gradient-boosted trees on the features above, read from JSON, walked in pure Python."""

    def __init__(self, model: Dict[str, Any]):
        self.model = model
        self.metadata: Dict[str, Any] = model.get("metadata", {}) or {}
        names = self.metadata.get("feature_names", FEATURE_NAMES)
        self.feature_names: List[str] = list(names)
        if self.feature_names != list(FEATURE_NAMES):
            raise ValueError("model feature names do not match this evaluator's features")
        self.trees: List[Dict[str, Any]] = list(model.get("tree_info", []))
        calibration = self.metadata.get("calibration", {}) or {"type": "none"}
        self.calibration_type = str(calibration.get("type", "none"))
        self.calibration = calibration
        self._a = float(calibration.get("a", 1.0))
        self._b = float(calibration.get("b", 0.0))
        self._x = [float(x) for x in calibration.get("x_out", [])]
        self._y = [float(y) for y in calibration.get("y_out", [])]
        if self.calibration_type not in ("none", "platt", "isotonic"):
            raise ValueError(f"unknown calibration type {self.calibration_type!r}")
        if self.calibration_type == "isotonic" and not (len(self._x) == len(self._y) and self._x):
            raise ValueError("isotonic calibration needs equal, non-empty x_out and y_out")
        self._check_trees()

    @classmethod
    def from_json(cls, path: str) -> "CompletionPrior":
        with open(path, "r", encoding="utf-8") as handle:
            return cls(json.load(handle))

    def _check_trees(self) -> None:
        """Fail at load time, not mid-scan: only numeric ``<=`` splits on known features are supported."""
        for tree in self.trees:
            stack = [tree["tree_structure"]]
            while stack:
                node = stack.pop()
                if "leaf_value" in node:
                    continue
                if node.get("decision_type", "<=") != "<=":
                    raise ValueError(f"unsupported split type {node['decision_type']!r}")
                if not 0 <= int(node["split_feature"]) < len(self.feature_names):
                    raise ValueError("split on a feature outside the feature list")
                stack.append(node["left_child"])
                stack.append(node["right_child"])

    @property
    def num_trees(self) -> int:
        return len(self.trees)

    def raw_score(self, features: Sequence[float]) -> float:
        """Sum of leaf values: LightGBM's raw score for a binary objective.

        Each feature is coerced to ``float`` first: a numpy float32 scalar compared against a
        Python-float threshold rounds the THRESHOLD to float32 (NumPy 2 weak promotion) and can
        send a boundary value down the other branch. The runtime always passes plain floats;
        the coercion is the guard that makes any caller safe.
        """
        values = [float(x) for x in features]
        total = 0.0
        for tree in self.trees:
            node = tree["tree_structure"]
            while "leaf_value" not in node:
                node = node["left_child"] if values[node["split_feature"]] <= node["threshold"] else node["right_child"]
            total += float(node["leaf_value"])
        return total

    def _isotonic(self, raw: float) -> float:
        """Piecewise-linear map between the knots (what scikit-learn's IsotonicRegression predicts)."""
        if raw <= self._x[0]:
            return self._y[0]
        if raw >= self._x[-1]:
            return self._y[-1]
        lo, hi = 0, len(self._x) - 1
        while hi - lo > 1:                               # x[lo] <= raw < x[hi]
            mid = (lo + hi) // 2
            if self._x[mid] <= raw:
                lo = mid
            else:
                hi = mid
        span = self._x[hi] - self._x[lo]
        if span <= 0.0:
            return self._y[lo]
        return self._y[lo] + (self._y[hi] - self._y[lo]) * (raw - self._x[lo]) / span

    def calibrate(self, raw: float) -> float:
        """Raw score -> probability, with the calibration fitted on the validation mazes.

        Isotonic already maps onto [0, 1] (its knots are probabilities), so its output is the
        probability. Platt shifts and scales the log-odds, which still needs the sigmoid.
        """
        if self.calibration_type == "isotonic":
            return self._isotonic(raw)
        score = self._a * raw + self._b
        if score >= 0.0:
            return 1.0 / (1.0 + math.exp(-score)) if score < 700.0 else 1.0
        exponential = math.exp(score) if score > -700.0 else 0.0
        return exponential / (1.0 + exponential)

    def p_features(self, features: Sequence[float]) -> float:
        """Calibrated P(open) of one edge, from its feature row."""
        return self.calibrate(self.raw_score(features))

    def p_open(self, maze_map: MazeMap, r: int, c: int, direction: Direction,
               ctx: Optional[MapContext] = None) -> Optional[float]:
        """P(open) for the edge ``(r, c, direction)``.

        None when the edge is already known (nothing to predict) or outside the grid.
        ``BORDER_PRIOR`` for an unobserved edge of the outer wall: an exit is looked for, not predicted.
        """
        ctx = ctx or MapContext(maze_map)
        state = ctx.state(r, c, direction)
        if state is None or state != WallState.UNKNOWN:
            return None
        dr, dc = direction.delta
        if not (0 <= r + dr < ctx.rows and 0 <= c + dc < ctx.cols):
            return BORDER_PRIOR
        return self.p_features(edge_features(ctx, r, c, direction))

    def probabilities(self, maze_map: MazeMap, ctx: Optional[MapContext] = None) -> Dict[Edge, float]:
        """P(open) for every internal UNKNOWN edge, keyed ``(r, c, "N" | "E")`` from the lower / left cell."""
        keys, rows = feature_rows(ctx or MapContext(maze_map))
        return dict(zip(keys, [self.p_features(row) for row in rows]))


def probabilities(prior: Prior, maze_map: MazeMap, ctx: Optional[MapContext] = None) -> Dict[Edge, float]:
    """P(open) per internal UNKNOWN edge under the model (``CompletionPrior``) or a baseline:
    ``"uniform"`` (0.5 everywhere) or ``"rules"`` (the three facts in ``rules_prior``)."""
    ctx = ctx or MapContext(maze_map)
    if isinstance(prior, CompletionPrior):
        return prior.probabilities(maze_map, ctx)
    if prior == "uniform":
        return {key: 0.5 for key in ctx.unknown_internal_edges()}
    if prior == "rules":
        return {key: rules_prior(ctx, key[0], key[1], _BY_LABEL[key[2]]) for key in ctx.unknown_internal_edges()}
    raise ValueError(f"unknown prior {prior!r}")


__all__ = [
    "BORDER_PRIOR", "CompletionPrior", "FEATURE_INDEX", "FEATURE_NAMES", "MapContext", "MODEL_SCHEMA",
    "RULES_DEFAULTS", "edge_features", "feature_rows", "probabilities", "rules_prior", "uniform_prior",
]

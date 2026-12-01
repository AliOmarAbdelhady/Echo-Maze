"""
Mock API & WebSocket gateway server for EchoMaze visual testing.
Implements the exact schemas and endpoints of ui_bridge and car-gateway:
- /api/status
- /api/autonomy
- /api/map
- /api/maze/heatmap
- /api/sim/pose
- /api/arm
- /api/disarm
- /api/estop
- /api/brain/realign
- /api/autonomy/start
- /api/teleop/acquire
- /api/teleop/release
- /ws/teleop
- /api/mode/toggle
- /ws/maze
- /api/maze/solve
- /ws/telemetry (20Hz broadcast)
- /api/mock/scenario (switch visual test scenarios)
"""

from __future__ import annotations
import asyncio
import copy
import json
import os
import sys
import time
from typing import Any, Dict, List, Optional, Set

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

app = FastAPI(title="EchoMaze Mock Gateway")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

SCENARIOS: Dict[str, Dict[str, Any]] = {
    "disarmed_place_robot": {
        "robot_state": "DISARMED",
        "armed": False,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7850,
        "battery_pct": 85.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 420,
        "right_range_mm": 380,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 0, "col": 0, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 0, "col": 0, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 1, "y": 1}, {"x": 3, "y": 2}, {"x": 5, "y": 4}],
    },
    "armed_idle": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7800,
        "battery_pct": 83.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 420,
        "right_range_mm": 380,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 1, "col": 1, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 1, "col": 1, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 1, "y": 2}, {"x": 3, "y": 2}, {"x": 5, "y": 4}],
    },
    "manual_driving": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7750,
        "battery_pct": 81.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 320,
        "left_range_mm": 400,
        "right_range_mm": 390,
        "pwm_l": 180,
        "pwm_r": 180,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 2, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 2, "heading": 1, "heading_label": "E"},
        "occupied_cells": [{"x": 2, "y": 3}, {"x": 3, "y": 2}, {"x": 5, "y": 4}],
    },
    "forward_blocked": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "wall refusal",
        "fault_mask": 0,
        "battery_mv": 7720,
        "battery_pct": 80.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 120,
        "left_range_mm": 290,
        "right_range_mm": 310,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "firmware_applied",
        "manual_blocked": "refused",
        "pose": {"row": 2, "col": 2, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 2, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 2, "y": 1}, {"x": 3, "y": 2}],
    },
    "escape_running": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "ESCAPE",
        "stage": "ESCAPING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7680,
        "battery_pct": 79.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 280,
        "left_range_mm": 350,
        "right_range_mm": 360,
        "pwm_l": 160,
        "pwm_r": 160,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 3, "col": 4, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 3, "col": 4, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 3, "y": 3}, {"x": 5, "y": 5}],
    },
    "escaped": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "ESCAPE",
        "stage": "ESCAPED",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7600,
        "battery_pct": 76.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 600,
        "left_range_mm": 800,
        "right_range_mm": 750,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 0, "col": -1, "heading": 3, "heading_label": "W", "inside_maze": False, "pose_known": False},
        "pose_known": False,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 0, "col": -1, "heading": 3, "heading_label": "W"},
        "occupied_cells": [{"x": 0, "y": 0}],
    },
    "a_to_b_arrived": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "A_TO_B",
        "stage": "ARRIVED",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7620,
        "battery_pct": 77.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 450,
        "left_range_mm": 500,
        "right_range_mm": 480,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 2, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": {"row": 2, "col": 2},
        "sim_pose": {"available": True, "row": 2, "col": 2, "heading": 1, "heading_label": "E"},
        "occupied_cells": [{"x": 1, "y": 2}, {"x": 2, "y": 3}],
    },
    "recover_modal_disarm": {
        "robot_state": "FAULT_ESTOP",
        "armed": False,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "E-STOP latched",
        "fault_mask": 1,
        "battery_mv": 7700,
        "battery_pct": 80.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 180,
        "left_range_mm": 300,
        "right_range_mm": 320,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 2, "y": 2}],
    },
    "recover_modal_ask_position_known": {
        "robot_state": "DISARMED",
        "armed": False,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7700,
        "battery_pct": 80.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 400,
        "right_range_mm": 400,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 2, "y": 2}],
    },
    "recover_modal_ask_position_unknown": {
        "robot_state": "DISARMED",
        "armed": False,
        "mode": "MANUAL",
        "stage": "IDLE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7650,
        "battery_pct": 78.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 400,
        "right_range_mm": 400,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 0, "col": 0, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": False},
        "pose_known": False,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 1, "col": 2, "heading": 1, "heading_label": "E"},
        "occupied_cells": [{"x": 1, "y": 1}],
    },
    "map_4x4": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "A_TO_B",
        "stage": "NAVIGATING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7800,
        "battery_pct": 84.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 380,
        "right_range_mm": 370,
        "pwm_l": 120,
        "pwm_r": 120,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 1, "col": 1, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 4, "cols": 4, "cell_size_m": 0.35},
        "goal": {"row": 3, "col": 3},
        "sim_pose": {"available": True, "row": 1, "col": 1, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 0, "y": 1}, {"x": 2, "y": 3}],
    },
    "map_5x7": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "A_TO_B",
        "stage": "NAVIGATING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7780,
        "battery_pct": 82.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 380,
        "right_range_mm": 370,
        "pwm_l": 140,
        "pwm_r": 140,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 5, "cols": 7, "cell_size_m": 0.35},
        "goal": {"row": 4, "col": 6},
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 1, "heading_label": "E"},
        "occupied_cells": [{"x": 1, "y": 2}, {"x": 3, "y": 4}, {"x": 6, "y": 0}],
    },
    "scan_scanning": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "SCAN",
        "stage": "SCANNING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7820,
        "battery_pct": 82.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 420,
        "right_range_mm": 380,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 1, "heading_label": "E"},
        "scan": {
            "coverage_pct": 40,
            "frontier_count": 6,
            "reachable_cells": 12,
            "surveyed_cells": 5,
            "known_edges": 18,
            "wall_edges": 8,
            "unreachable_cells": None,
            "unreachable_edges": None,
            "reason": None,
        },
        "occupied_cells": [{"x": 1, "y": 1}, {"x": 3, "y": 2}],
    },
    "scan_stopping": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "SCAN",
        "stage": "SCAN_STOPPING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7820,
        "battery_pct": 82.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 420,
        "right_range_mm": 380,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 1, "heading_label": "E"},
        "scan": {
            "coverage_pct": 40,
            "frontier_count": 6,
            "reachable_cells": 12,
            "surveyed_cells": 5,
            "known_edges": 18,
            "wall_edges": 8,
            "unreachable_cells": None,
            "unreachable_edges": None,
            "reason": None,
        },
        "occupied_cells": [{"x": 1, "y": 1}, {"x": 3, "y": 2}],
    },
    "scan_paused": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "SCAN",
        "stage": "SCAN_PAUSED",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7820,
        "battery_pct": 82.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 420,
        "right_range_mm": 380,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 2, "col": 3, "heading": 1, "heading_label": "E", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 2, "col": 3, "heading": 1, "heading_label": "E"},
        "scan": {
            "coverage_pct": 40,
            "frontier_count": 6,
            "reachable_cells": 12,
            "surveyed_cells": 5,
            "known_edges": 18,
            "wall_edges": 8,
            "unreachable_cells": None,
            "unreachable_edges": None,
            "reason": None,
        },
        "occupied_cells": [{"x": 1, "y": 1}, {"x": 3, "y": 2}],
    },
    "scan_complete": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "SCAN",
        "stage": "SCAN_COMPLETE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7800,
        "battery_pct": 80.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 450,
        "left_range_mm": 400,
        "right_range_mm": 410,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 0, "col": 0, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 0, "col": 0, "heading": 0, "heading_label": "N"},
        "scan": {
            "coverage_pct": 100,
            "frontier_count": 0,
            "reachable_cells": 16,
            "surveyed_cells": 16,
            "known_edges": 32,
            "wall_edges": 14,
            "unreachable_cells": 0,
            "unreachable_edges": 0,
            "reason": None,
        },
        "occupied_cells": [{"x": 1, "y": 1}, {"x": 3, "y": 2}, {"x": 5, "y": 4}],
    },
    "scan_incomplete": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "SCAN",
        "stage": "SCAN_INCOMPLETE",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7780,
        "battery_pct": 78.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 200,
        "left_range_mm": 250,
        "right_range_mm": 300,
        "pwm_l": 0,
        "pwm_r": 0,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 1, "col": 2, "heading": 2, "heading_label": "S", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 8, "cols": 8, "cell_size_m": 0.35},
        "goal": None,
        "sim_pose": {"available": True, "row": 1, "col": 2, "heading": 2, "heading_label": "S"},
        "scan": {
            "coverage_pct": 75,
            "frontier_count": 2,
            "reachable_cells": 14,
            "surveyed_cells": 10,
            "known_edges": 25,
            "wall_edges": 11,
            "unreachable_cells": None,
            "unreachable_edges": None,
            "reason": "Pose uncertain: cannot confirm edge without localization",
        },
        "occupied_cells": [{"x": 1, "y": 1}],
    },
    "map_16x16": {
        "robot_state": "ARMED",
        "armed": True,
        "mode": "A_TO_B",
        "stage": "EXPLORING",
        "fault_reason": "",
        "fault_mask": 0,
        "battery_mv": 7750,
        "battery_pct": 81.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "range_mm": 350,
        "left_range_mm": 380,
        "right_range_mm": 370,
        "pwm_l": 150,
        "pwm_r": 150,
        "pwm_source": "requested",
        "manual_blocked": "",
        "pose": {"row": 0, "col": 0, "heading": 0, "heading_label": "N", "inside_maze": True, "pose_known": True},
        "pose_known": True,
        "maze": {"rows": 16, "cols": 16, "cell_size_m": 0.35},
        "goal": {"row": 8, "col": 8},
        "sim_pose": {"available": True, "row": 0, "col": 0, "heading": 0, "heading_label": "N"},
        "occupied_cells": [{"x": 2, "y": 2}, {"x": 7, "y": 7}, {"x": 12, "y": 12}, {"x": 5, "y": 10}],
    },
}

class CurrentState:
    def __init__(self):
        self.scenario_name = "armed_idle"
        self.data: Dict[str, Any] = copy.deepcopy(SCENARIOS["armed_idle"])
        self.clients: Set[WebSocket] = set()

    def set_scenario(self, name: str, overrides: Optional[Dict[str, Any]] = None):
        if name in SCENARIOS:
            self.scenario_name = name
            self.data = copy.deepcopy(SCENARIOS[name])
            if overrides:
                self.data.update(overrides)
        elif overrides:
            self.scenario_name = name
            self.data.update(overrides)

state = CurrentState()

class ScenarioPayload(BaseModel):
    scenario: str
    overrides: Optional[Dict[str, Any]] = None

@app.post("/api/mock/scenario")
async def post_scenario(payload: ScenarioPayload):
    state.set_scenario(payload.scenario, payload.overrides)
    return {"status": "ok", "scenario": state.scenario_name, "state": state.data["robot_state"]}

@app.get("/api/mock/scenario")
async def get_scenario():
    return {"scenario": state.scenario_name, "state": state.data}

@app.get("/api/status")
async def get_status():
    d = state.data
    return {
        "robot_state": d.get("robot_state", "DISARMED"),
        "state": d.get("robot_state", "DISARMED"),
        "armed": d.get("armed", False),
        "source": "SIMULATION",
        "fault_mask": d.get("fault_mask", 0),
        "fault_reason": d.get("fault_reason", ""),
        "valid": True,
        "battery_mv": d.get("battery_mv", 7800),
        "battery_pct": d.get("battery_pct", 83.0),
        "ticks_l": d.get("ticks_l", 0),
        "ticks_r": d.get("ticks_r", 0),
        "range_mm": d.get("range_mm", 350),
        "front_range_mm": d.get("range_mm", 350),
        "left_range_mm": d.get("left_range_mm", 420),
        "right_range_mm": d.get("right_range_mm", 380),
        "pwm_l": d.get("pwm_l", 0),
        "pwm_r": d.get("pwm_r", 0),
        "pwm_source": d.get("pwm_source", "requested"),
        "manual_blocked": d.get("manual_blocked", ""),
        "wheel_slip": False,
        "x": 0.0,
        "y": 0.0,
        "theta": 0.0,
        "pose": d.get("pose"),
        "pose_known": d.get("pose_known", True),
        "telemetry_rate_hz": 20.0,
    }

@app.get("/api/autonomy")
async def get_autonomy():
    d = state.data
    return {
        "mode": d.get("mode", "MANUAL"),
        "stage": d.get("stage", "IDLE"),
        "fault_reason": d.get("fault_reason", ""),
        "goal": d.get("goal"),
        "pose": d.get("pose"),
        "pose_known": d.get("pose_known", True),
        "maze": d.get("maze", {"rows": 8, "cols": 8, "cell_size_m": 0.35}),
        "planned_path": [],
        "explored_percent": 35.0,
        "scan": d.get("scan"),
    }

@app.get("/api/map")
async def get_map():
    d = state.data
    maze = d.get("maze", {"rows": 8, "cols": 8, "cell_size_m": 0.35})
    cols = maze.get("cols", 8)
    rows = maze.get("rows", 8)
    occupied = d.get("occupied_cells", [])
    grid = [0] * (rows * cols)
    for pt in occupied:
        x, y = int(pt.get("x", 0)), int(pt.get("y", 0))
        if 0 <= y < rows and 0 <= x < cols:
            grid[y * cols + x] = 100

    occupied_count = sum(1 for v in grid if v > 50)
    return {
        "width": cols,
        "height": rows,
        "resolution": maze.get("cell_size_m", 0.35),
        "origin": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "data": grid,
        "occupied_cells": occupied,
        "stats": {
            "total_cells": rows * cols,
            "free_cells": rows * cols - occupied_count,
            "occupied_cells": occupied_count,
            "unknown_cells": 0,
        },
    }

@app.get("/api/maze/heatmap")
async def get_heatmap():
    d = state.data
    maze = d.get("maze", {"rows": 8, "cols": 8, "cell_size_m": 0.35})
    cols = maze.get("cols", 8)
    rows = maze.get("rows", 8)
    return {
        "width": cols,
        "height": rows,
        "data": [i % 100 for i in range(rows * cols)],
    }

@app.get("/api/sim/pose")
async def get_sim_pose():
    d = state.data
    return d.get("sim_pose", {"available": True, "row": 0, "col": 0, "heading": 0, "heading_label": "N"})

@app.post("/api/arm")
async def post_arm():
    state.data["robot_state"] = "ARMED"
    state.data["armed"] = True
    return {"status": "ok", "state": "ARMED", "message": "Motors armed"}

@app.post("/api/disarm")
async def post_disarm():
    state.data["robot_state"] = "DISARMED"
    state.data["armed"] = False
    return {"status": "ok", "state": "DISARMED", "message": "Motors disarmed"}

@app.post("/api/estop")
async def post_estop():
    state.data["robot_state"] = "FAULT_ESTOP"
    state.data["armed"] = False
    state.data["fault_mask"] = 1
    state.data["fault_reason"] = "E-STOP latched"
    return {"status": "ok", "state": "FAULT_ESTOP", "message": "E-STOP latched"}

@app.post("/api/brain/realign")
async def post_realign(body: Dict[str, Any]):
    r = body.get("start_row", 0)
    c = body.get("start_col", 0)
    h = body.get("start_heading", 0)
    labels = ["N", "E", "S", "W"]
    state.data["pose"] = {
        "row": r,
        "col": c,
        "heading": h,
        "heading_label": labels[h % 4],
        "inside_maze": True,
        "pose_known": True,
    }
    state.data["pose_known"] = True
    return {"status": "ok", "message": f"Realigned to ({r},{c},{h})"}

@app.post("/api/autonomy/start")
async def post_autonomy_start(body: Dict[str, Any]):
    mode = body.get("mode", "MANUAL")
    goal = body.get("goal_cell")
    state.data["mode"] = mode
    if mode == "ESCAPE":
        state.data["stage"] = "ESCAPING"
    elif mode == "A_TO_B":
        state.data["stage"] = "NAVIGATING"
        state.data["goal"] = goal
    elif mode == "SCAN":
        state.data["stage"] = "SCANNING"
        if not state.data.get("scan"):
            state.data["scan"] = {
                "coverage_pct": 40,
                "frontier_count": 6,
                "reachable_cells": 12,
                "surveyed_cells": 5,
                "known_edges": 18,
                "wall_edges": 8,
                "unreachable_cells": None,
                "unreachable_edges": None,
                "reason": None,
            }
    else:
        state.data["stage"] = "IDLE"
    return await get_autonomy()

@app.post("/api/autonomy/stop")
async def post_autonomy_stop():
    state.data["stage"] = "SCAN_STOPPING"
    auton = await get_autonomy()
    return {"status": "ACCEPTED", "message": "Scan stopping", **auton}

@app.post("/api/teleop/acquire")
async def post_teleop_acquire(body: Dict[str, Any]):
    client_id = body.get("client_id", "mock-client")
    duration_ms = body.get("duration_ms", 2000)
    expires_at = int(time.time() * 1000) + duration_ms
    return {
        "granted": True,
        "lease": {
            "client_id": client_id,
            "duration_ms": duration_ms,
            "expires_at_ms": expires_at,
        },
    }

@app.post("/api/teleop/release")
async def post_teleop_release(body: Dict[str, Any]):
    return {"status": "ok"}

@app.post("/ws/teleop")
async def post_teleop_drive(body: Dict[str, Any]):
    return {"status": "ok"}

@app.post("/api/mode/toggle")
async def post_mode_toggle():
    return {"source": "SIMULATION"}

@app.post("/ws/maze")
async def post_maze_toggle(body: Dict[str, Any]):
    return {"status": "ok"}

@app.post("/api/maze/solve")
async def post_maze_solve(body: Dict[str, Any]):
    return {"status": "ok"}

@app.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket):
    await websocket.accept()
    state.clients.add(websocket)
    try:
        while True:
            d = state.data
            frame = {
                "ms": int(time.time() * 1000),
                "ack": 1,
                "state": d.get("robot_state", "DISARMED"),
                "robot_state": d.get("robot_state", "DISARMED"),
                "ticks_l": d.get("ticks_l", 0),
                "ticks_r": d.get("ticks_r", 0),
                "front_range_mm": d.get("range_mm", 350),
                "range_mm": d.get("range_mm", 350),
                "left_range_mm": d.get("left_range_mm", 420),
                "right_range_mm": d.get("right_range_mm", 380),
                "valid": True,
                "fault": d.get("fault_mask", 0),
                "fault_mask": d.get("fault_mask", 0),
                "fault_reason": d.get("fault_reason", ""),
                "pwm_l": d.get("pwm_l", 0),
                "pwm_r": d.get("pwm_r", 0),
                "pwm_source": d.get("pwm_source", "requested"),
                "manual_blocked": d.get("manual_blocked", ""),
                "battery_mv": d.get("battery_mv", 7800),
                "battery_pct": d.get("battery_pct", 83.0),
                "wheel_slip": False,
                "x": 0.0,
                "y": 0.0,
                "theta": 0.0,
                "pose": d.get("pose"),
                "pose_known": d.get("pose_known", True),
                "mode": d.get("mode", "MANUAL"),
                "stage": d.get("stage", "IDLE"),
                "maze": d.get("maze", {"rows": 8, "cols": 8, "cell_size_m": 0.35}),
                "scan": d.get("scan"),
                "autonomy": await get_autonomy(),
            }
            await websocket.send_text(json.dumps(frame))
            await asyncio.sleep(0.05)
    except WebSocketDisconnect:
        pass
    finally:
        state.clients.discard(websocket)

if __name__ == "__main__":
    import uvicorn
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8085
    uvicorn.run(app, host="0.0.0.0", port=port, log_level="warning")

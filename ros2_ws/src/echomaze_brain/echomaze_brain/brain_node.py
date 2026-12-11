"""
brain_node.py
~~~~~~~~~~~~~
ROS 2 wrapper node for echomaze_brain core library.
Consumes CELL_OBS and primitive execution results, orchestrates the complete
autonomous micromouse flow:
  1. EXPLORE: flood-fill exploration towards goal & candidate shortcuts until proven
  2. RETURN: navigation back to start (0, 0)
  3. SPEED RUN: high-speed traversal along the proven optimal path
Publishes:
  - nav_msgs/OccupancyGrid on /map
  - visualization_msgs/MarkerArray on /maze/markers
  - std_msgs/String (JSON) on /maze/state
"""

from __future__ import annotations
import json
import math
import os
import signal
import threading
import time
from contextlib import nullcontext
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node

from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from echomaze_interfaces.action import ExecutePrimitive
from echomaze_interfaces.msg import CellObs
from echomaze_interfaces.srv import AgentMotion, ConfigureMaze, Realign, SetAutonomy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from echomaze_brain.core.types import (
    CellObservation,
    Direction,
    GoalConfig,
    PlannedAction,
    Pose,
    Primitive,
    WallState,
    heading_from_arm_reference,
)
from echomaze_brain.core.maze_map import MazeMap
from echomaze_brain.core.pose_tracker import PoseTracker
from echomaze_brain.core.flood_fill import INF, flood_fill, find_shortest_path
from echomaze_brain.core.planner import plan_primitives
from echomaze_brain.core.explorer import Explorer, ExplorationStatus
from echomaze_brain.core.navigator import Navigator, NavMode, NavStatus, OBSTACLE_REASON, TRAVEL_UNVERIFIED_REASON, TravelAnchor, PARTIAL_FRONT_STOP_MM, PARTIAL_EDGE_WINDOW_MM, PARTIAL_TRAVEL_MARGIN_MM
from echomaze_brain.core.scan_explorer import ScanExplorer
from echomaze_brain.core.front_check import (
    FrontBandParams, FrontCheckParams, FrontClass, FrontVerdict, SidePostParams, TravelCheckParams, TravelVerdict, check_front, check_side_post_transition, check_travel,
    classify_front_reading, fold_offset_mm, _stable_median,
)
from echomaze_brain.core.pose_uncertainty import ForeAftUncertainty, centred_side_ranges, lateral_offset_mm
from echomaze_brain.core.range_kalman import fuse_fore_aft_travel


def _side_belief(state):
    """Map wall state -> centred_side_ranges belief: True WALL, False OPEN, None UNKNOWN."""
    if state == WallState.WALL:
        return True
    if state == WallState.OPEN:
        return False
    return None
from echomaze_brain.core.exporters import export_occupancy_grid, export_maze_state_update
from echomaze_brain.core.look_log import format_look
from echomaze_brain.core import maze_parts
from echomaze_brain.core.heading_check import (HeadingCheckParams, arbitrate_gyro_heading, check_heading_after_turn,
                                               quarter_turns_cw)
from echomaze_brain.core.geometry import MazeGeometry
from echomaze_brain.core.state_store import load_state, save_state
from echomaze_brain.core.motion_budget import result_wait_s
from echomaze_brain.core.why_feed import (
    AcousticEvidence, WhyFeed, acoustic_evidence, action_direction, map_evidence, semantic_part_of,
)


LINK_LOST_REASON = 6  # PrimitiveFailReason.LINK_LOST: motors cut by the link watchdog, re-ARM needed
SHUTDOWN_REASON = "SHUTDOWN"  # the node is shutting down: no primitive is sent or awaited
SHUTDOWN_JOIN_S = 5.0  # bound on joining the autonomy thread / executor callbacks at shutdown


def _independent_range_values(
    samples: List[Tuple[float, Optional[float]]],
    after: float,
    min_spacing_s: float,
    limit: int,
) -> List[Optional[float]]:
    """Select readings far enough apart to represent independent sonar refreshes.

    The bridge currently republishes one firmware range in every telemetry frame,
    so receive timestamps alone do not identify a new HC-SR04 acquisition.  Time
    decimation prevents three repeated pre-motion values from becoming a false
    post-motion median.  ``sensor_msgs/Range`` defines its header stamp as the
    time the ranger returned the reading, but the current bridge cannot preserve
    that acquisition time from protocol v2 telemetry:
    https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Range.msg
    The HC-SR04 sheet independently recommends measurement cycles over 60 ms:
    https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
    """
    chosen: List[Optional[float]] = []
    last_t: Optional[float] = None
    for stamp, value in samples:
        if stamp <= after:
            continue
        if last_t is not None and stamp - last_t < min_spacing_s:
            continue
        chosen.append(value)
        last_t = stamp
        if len(chosen) >= limit:
            break
    return chosen

PRIMITIVE_TYPE_MAP = {
    Primitive.FWD_CELL: 1,
    Primitive.TURN_L90: 2,
    Primitive.TURN_R90: 3,
    Primitive.TURN_180: 4,
    Primitive.HALT: 5,
    Primitive.RECENTRE: 6,
}

# /agent/motion (AgentMotion.srv) request codes. 1-5 are the firmware primitives above; 7 is one cell backwards
# as a brain-side composite (TURN_180, FWD_CELL 1, TURN_180): the firmware has no reverse primitive.
AGENT_FWD_CELL, AGENT_TURN_L90, AGENT_TURN_R90, AGENT_TURN_180, AGENT_HALT, AGENT_BACK_CELL = 1, 2, 3, 4, 5, 7
AGENT_PRIMITIVES = {
    AGENT_FWD_CELL: Primitive.FWD_CELL,
    AGENT_TURN_L90: Primitive.TURN_L90,
    AGENT_TURN_R90: Primitive.TURN_R90,
    AGENT_TURN_180: Primitive.TURN_180,
}
# Decision-ring label of each /agent/motion request.
AGENT_LABELS = {
    AGENT_FWD_CELL: "FWD_CELL", AGENT_TURN_L90: "TURN_L90", AGENT_TURN_R90: "TURN_R90",
    AGENT_TURN_180: "TURN_180", AGENT_BACK_CELL: "MOVE_BACK",
}
AGENT_MAX_FWD_CELLS = 3
# Mirrors RUNNING_STAGES in echomaze_ui_bridge (assistant_tools.py / server.py): the stages in which the
# Navigator owns the motors and an agent request must not touch them.
AGENT_RUNNING_STAGES = ("EXPLORING", "ESCAPING", "NAVIGATING", "RETURNING", "SPEED_RUN", "SCANNING")
AGENT_BUSY_MESSAGE = "an agent motion is already executing; wait for it to finish or say stop"
# A primitive that failed with one of these never reached the motors: the robot did not move.
AGENT_NOT_DISPATCHED = ("goal rejected",)
AGENT_REPLACED_MESSAGE = "the robot was re-placed (realign) during the motion: the move is not counted; repeat it"
# A turn that did not complete leaves the heading UNKNOWN: the brain sees no yaw evidence of how far the pivot got,
# so neither the cell nor the facing is trusted until the owner places the robot again. The gateway turns this state
# into its own WHY + HOW TO FIX, so the brain states the fact and what it will not do, nothing more.
AGENT_HEADING_UNCERTAIN = ("the heading is now uncertain and no autonomous run will start until the robot is "
                           "placed again (tap its square in Place the car)")
AGENT_HEADING_UNCERTAIN_START = (
    "cannot start autonomous navigation: the heading is uncertain after a turn that did not complete; "
    "place the car again (tap its square in Place the car)")
# What the owner should read for a firmware PrimitiveFailReason (the action carries only the number;
# proto_types.h). 6 (LINK_LOST) is handled before this table.
AGENT_FAIL_REASONS = {
    1: "blocked by an obstacle", 2: "timed out", 3: "stalled", 4: "cut short by a stop or abort",
    5: "IMU yaw error", 7: "travel unverified",
}


def _agent_reason_text(reason: str) -> str:
    """"TIMEOUT/FAILED reason=1" -> "blocked by an obstacle"; anything else is returned as it is."""
    code = reason.rsplit("reason=", 1)[-1].strip()
    return AGENT_FAIL_REASONS.get(int(code), reason) if code.isdigit() else reason


def _edge_fingerprint(maze_map: MazeMap) -> tuple:
    """The state of every edge of the map, read through the public API. A maze-parts label can change exactly
    when this changes (the labels depend on edge states and nothing else), so it is the cache key."""
    return tuple(maze_map.get_wall_state(r, c, d)
                 for r in range(maze_map.height) for c in range(maze_map.width) for d in Direction)


class _AgentRequest:
    """/agent/motion: what validation read under self._lock. Everything after runs without the lock."""

    def __init__(self, pose: Pose, maze_map: MazeMap, certain: bool, realign_count: int, request_id: int,
                 heading_uncertain: bool = False):
        self.pose = pose                    # belief pose before the move
        self.maze_map = maze_map
        self.certain = certain              # the belief pose was trusted (not invalidated by manual driving / an earlier move)
        self.heading_uncertain = heading_uncertain  # an earlier turn did not complete: the facing is unknown until Recover
        self.realign_count = realign_count  # a realign during the move re-placed the robot: fold nothing
        self.request_id = request_id        # id of the last dispatched primitive: any other dispatcher (a STOP) bumps it


class EchoMazeBrainNode(Node):
    def __init__(
        self,
        maze_width: Optional[int] = None,
        maze_height: Optional[int] = None,
        start_heading: Optional[int] = None,
        maze_metadata: Optional[str] = None,
        parameter_overrides: Optional[list] = None,
    ):
        overrides = [] if start_heading is None else [Parameter("start_heading", value=int(start_heading))]
        overrides += list(parameter_overrides or [])
        if maze_metadata is not None:
            overrides.append(Parameter("maze_metadata", value=str(maze_metadata)))
        super().__init__("echomaze_brain_node", parameter_overrides=overrides)

        # Parameters
        self.declare_parameter("maze_width", 16)
        self.declare_parameter("maze_height", 16)
        # R6 (2026-11-20 replay RCA): the maze geometry has TWO numbers and the car launch must set both.
        # cell_pitch_m = centre-to-centre distance (0.365 = 0.35 inner + 0.015 wall) -> EVERY distance rule:
        # travel ruler, pose-ambiguous band, fold offsets, world-coordinate exports. cell_inner_m = the free
        # interior (0.35). cell_size_m is kept as the deprecated inner-size alias (older params files).
        self.declare_parameter("cell_size_m", 0.35)
        self.declare_parameter("cell_pitch_m", 0.365)
        self.declare_parameter("cell_inner_m", 0.35)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("start_row", 0)
        self.declare_parameter("start_col", 0)
        self.declare_parameter("start_heading", -1)  # required: 0=N 1=E 2=S 3=W
        # Optional generator metadata (tools/gen_maze_world.py --out-json). Overrides the
        # maze size, cell pitch, start cell and goal cells when given.
        self.declare_parameter("maze_metadata", "")
        # Firmware heading is relative to its successful DISARMED->ARM frame,
        # mapped into maze cardinals from the configured start_heading.
        self.declare_parameter("use_absolute_heading", True)
        # Requirement B (2026-11-19): a side echo counts as maze structure only within this
        # distance (one 365 mm cell pitch + ~35 mm sensor-mount margin). Farther echoes
        # (room walls / furniture within the HC-SR04 4 m range) are neutral for the exit
        # decision. Requirement A: consecutive blind-FWD (TRAVEL_UNVERIFIED) failures that
        # end autonomy in a SAFE FAULT.
        self.declare_parameter("exit_echo_near_mm", 400.0)
        self.declare_parameter("unverified_fwd_limit", 3)
        self.declare_parameter("scan_turn_retry_limit", 3)
        self.declare_parameter("scan_k0_stall_limit", 2)      # trusted/untrusted k=0 FWD stalls on one SCAN edge before it is blocked
        self.declare_parameter("resense_attempts", 2)
        # CELL_OBS arrives after the firmware look: OBS_MIN_VALID x OBS_SAMPLE_MS (0.9 s) normally, up to
        # OBS_MAX_SAMPLES x OBS_SAMPLE_MS (12 x 180 = 2.16 s) when a side never echoes (open to far space).
        # The wait must exceed that worst case plus link latency: a re-sense STOP sent earlier restarts the look,
        # so the report could never arrive (real car 2026-12-09: scan INCOMPLETE facing out of the maze).
        # test_obs_wait_covers_firmware_look.py ties this to robot_config.h. Never wait less than 1.5 s.
        self.declare_parameter("obs_wait_s", 3.0)
        # Sonar check of the heading after every turn (core/heading_check.py): corrects the heading frame when the
        # gyro-reported cardinal is contradicted by the ranges and exactly one other heading fits them.
        self.declare_parameter("turn_heading_check_enabled", True)
        # Post-FWD front-range plausibility check (defence in depth; core/front_check.py)
        self.declare_parameter("bridge_silent_s", 1.5)   # /robot_state silent this long mid-primitive -> LINK_LOST
        # Durable state (core/state_store.py): last position, maze geometry, heading frame and the mission in progress.
        # "" disables it (tests). The car launcher passes $ECHOMAZE_ROOT/logs/state/brain_state.json.
        self.declare_parameter("state_file", "")
        # Owner decision 2026-12-09 (AGENTS.md section 0 rule 2 amended): after a link loss or a car reboot the brain
        # re-arms by itself and continues the interrupted mission from the saved position. E-STOP never resumes.
        self.declare_parameter("auto_resume", False)
        self.declare_parameter("auto_resume_arm_retry_s", 3.0)
        self.declare_parameter("front_check_enabled", True)
        self.declare_parameter("front_check_front_stop_mm", 61.0)   # FRONT_STOP 50 + lead 11
        self.declare_parameter("front_check_wall_tol_mm", 40.0)
        self.declare_parameter("front_check_open_min_mm", 250.0)
        self.declare_parameter("front_check_samples", 3)
        self.declare_parameter("front_check_settle_s", 0.3)        # wait after DONE before sampling
        self.declare_parameter("front_check_timeout_s", 2.0)       # max wait for the fresh samples
        # Telemetry repeats the latest channel value at ~44 Hz. Space samples by the HC-SR04's documented
        # minimum 60 ms measurement cycle, rather than exactly one 120 ms three-sonar cycle: exact-cycle
        # decimation can phase-lock to periodic interference and select only the bad readings. The 300 ms
        # post-DONE settle already spans multiple front acquisitions, so this remains fresh post-motion evidence.
        # https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
        self.declare_parameter("front_check_independent_sample_s", 0.06)
        # True (default, fail closed): missing front telemetry after DONE -> STOP re-sense -> FAULT.
        # False: warn and skip (only for benches without a /range/front publisher).
        self.declare_parameter("front_check_require_samples", True)
        # Batch-7 RCA (A2/A3). ONE look classification for SCAN (replaces the 232.5 mm FRONT_STOP + pitch/2 split):
        # a centred robot reads the adjacent wall at ``nominal`` (FRONT_STOP 50 - sim sonar bias 5 = 45 mm; calibrate on
        # hardware) or the next one at nominal + pitch; readings between WALL_MAX = nominal + tol and OPEN_MIN =
        # nominal + pitch - tol (105 / 350 mm) are "pose ambiguous": no look is recorded and a fore-aft re-centre is
        # requested. The firmware's FRONT_IMMEDIATE_OBSTACLE gate (250 mm) lies inside this band, so a brain FWD can no
        # longer be refused by it.
        self.declare_parameter("front_band_nominal_mm", 45.0)
        self.declare_parameter("front_band_tolerance_mm", 60.0)
        # R4 (2026-11-20 replay RCA, A2): a brain-requested re-centre ran only 2 attempts whose creeps
        # undershot (23-53 mm of a ~154 mm offset), ending 16 mm short of the open band -> fault. Now 3
        # attempts; the firmware commands the measured offset per step and continues on right-direction
        # undershoots (RECENTER_WIDE_VERIFY_MIN_MM), re-measuring between steps.
        self.declare_parameter("recentre_max_attempts", 3)          # brain-requested re-centres per directed pose
        self.declare_parameter("recentre_max_offset_mm", 60.0)      # |fore-aft offset| a re-centre may correct (firmware RECENTER_MAX_MOVE_MM=120, clamped to 60 mm)
        # R34 (FIX 3): firmware RECENTER_MAX_FRONT_MM = 570 (firmware_esp32/include/robot_config.h:337); tick-level
        # re-centre accepts a valid front echo up to this range so k=1 end walls (~410 mm) can re-anchor after a pivot.
        self.declare_parameter("recentre_max_front_mm", 570.0)
        # Pose uncertainty (core/pose_uncertainty.py, R2): sigma values are p90 estimates from the
        # measured pivot-scrub distribution (per cell visit 1/2/3 turns -> p90 47/68/100 mm; the old
        # RSS-of-sd model reached only 33-43 mm and re-anchored too late). fa_reanchor_sigma_mm 55 sits
        # just under the 60 mm ambiguity tolerance: two pivots in one visit (p90 68) already demand a
        # re-anchor before the next fore-aft-sensitive decision. Lateral uncertainty (sigma_lat) grows
        # with the same table and is reset by any valid side echo in the corridor band.
        self.declare_parameter("fa_pivot_sigma_mm", 19.0)
        self.declare_parameter("fa_reanchor_sigma_mm", 55.0)
        # R34: above pitch/4 (91 mm) of fore-aft p90 error the pose may be about the neighbouring cell, so side ranges
        # (LATERAL evidence) cannot make it certain and no look is recorded certain (RCA-R34.md 7.6 / 7.8).
        self.declare_parameter("fa_certain_max_sigma_mm", 90.0)
        # Motion/range fusion for the NEW uncertainty added by one FWD. It never
        # overrides earlier pivot uncertainty, and only runs after the existing
        # same-wall travel ruler accepts stable pre/post samples. One-line rollback:
        self.declare_parameter("fa_kalman_enabled", True)
        self.declare_parameter("fa_kalman_motion_sigma_mm", 45.0)
        self.declare_parameter("fa_kalman_range_sigma_mm", 5.0)
        self.declare_parameter("fa_kalman_gate_nis", 9.0)
        # Travel corroboration: front sonar before/after FWD = distance actually driven (see core/front_check.py)
        self.declare_parameter("travel_check_enabled", True)
        self.declare_parameter("travel_check_margin_mm", 60.0)       # beyond half a pitch + this -> mismatch
        self.declare_parameter("travel_check_max_spread_mm", 40.0)   # 3 samples of one reading must agree
        self.declare_parameter("travel_check_max_range_mm", 3500.0)
        # R5 (2026-11-20 replay RCA): the front ruler's RELIABLE window, from beam geometry. The HC-SR04
        # cone is ~15 deg (half-angle 7.5 deg; the sim sonar fires 15x5 rays over +-7.5 deg). A side wall
        # ~100 mm lateral of the beam centreline (the centred-robot side gap, (350-150)/2) enters the cone
        # at 100/tan(7.5 deg) ~ 760 mm: beyond that, a front "echo" can be a side-wall graze that does not
        # shorten with travel (A3: 1.1-1.3 m grazes), so a completed FWD is TRAVEL_UNVERIFIED-but-accepted
        # there, never a stall fault on the ruler's silence alone.
        self.declare_parameter("far_echo_reliable_window_mm", 760.0)
        # Side-graze gate (fix 3, 2026-11-17): a flank wall of THIS cell reads ~100 mm centred
        # and <= ~170 mm even with heavy lateral slip; 180-220 mm echoes are corner-post grazes
        # from beyond this cell's edge (soak s11: wrong WALL at H(3,0) with lateral slip
        # x=0.185 m). A WALL bit whose raw side range is above this becomes UNKNOWN (no
        # evidence). 0 disables the gate (then every WALL bit is kept as sent).
        self.declare_parameter("side_graze_max_mm", 170.0)
        # Side-post travel verification (Builder Slice 1): when front sonar is blind (NO_DATA),
        # side-sonar step transitions at cell boundaries verify forward cell advance.
        self.declare_parameter("side_post_check_enabled", True)
        self.declare_parameter("side_post_near_max_mm", 160.0)
        self.declare_parameter("side_post_far_min_mm", 280.0)
        self.declare_parameter("side_post_min_confidence", 0.8)
        # Manual-driving pose trust (2026-11-18, design decision): the brain cannot see
        # teleop motion (no encoders; /manual/drive carries only the operator's intent), so
        # manual displacement beyond this bound (or rotation beyond manual_pose_invalidate_deg)
        # invalidates the cell belief. A realign/placed start is assumed within ~±40 mm of the
        # cell centre (the same centring assumption the firmware's FWD anchor makes at ±120 mm).
        self.declare_parameter("manual_pose_invalidate_mm", 40.0)
        self.declare_parameter("manual_pose_invalidate_deg", 20.0)

        # Profile / Post-r26 A/B test parameters (r30/r31)
        raw_profile = os.environ.get("ECHOMAZE_BRAIN_PROFILE", "current").strip().lower()
        if raw_profile == "safe26":
            profile = "safe26"
            d_far_echo = False
            d_total_look = False
            d_seal_gate = True
            d_no_direct = True
            d_reanchor_lat = False
            d_post_turn = False
        elif raw_profile == "r26":
            profile = "r26"
            d_far_echo = False
            d_total_look = False
            d_seal_gate = False
            d_no_direct = False
            d_reanchor_lat = False
            d_post_turn = False
        else:
            profile = "current"
            d_far_echo = True
            d_total_look = True
            d_seal_gate = True
            d_no_direct = True
            d_reanchor_lat = True
            d_post_turn = True

        self.profile = profile
        self.declare_parameter("far_echo_k0_two_hypothesis", d_far_echo)
        self.declare_parameter("total_look_bound", d_total_look)
        self.declare_parameter("completion_seal_gate", d_seal_gate)
        self.declare_parameter("no_direct_open_to_wall", d_no_direct)
        self.declare_parameter("reanchor_lateral_verify", d_reanchor_lat)
        self.declare_parameter("post_turn_close_front", d_post_turn)

        self.far_echo_k0_two_hypothesis = bool(
            self.get_parameter("far_echo_k0_two_hypothesis").get_parameter_value().bool_value
        )
        self.total_look_bound = bool(
            self.get_parameter("total_look_bound").get_parameter_value().bool_value
        )
        self.completion_seal_gate = bool(
            self.get_parameter("completion_seal_gate").get_parameter_value().bool_value
        )
        self.no_direct_open_to_wall = bool(
            self.get_parameter("no_direct_open_to_wall").get_parameter_value().bool_value
        )
        self.reanchor_lateral_verify = bool(
            self.get_parameter("reanchor_lateral_verify").get_parameter_value().bool_value
        )
        self.post_turn_close_front = bool(
            self.get_parameter("post_turn_close_front").get_parameter_value().bool_value
        )
        has_post_turn_override = "post_turn_close_front" in getattr(self, "_parameter_overrides", {})
        if not self.reanchor_lateral_verify and not has_post_turn_override:
            self.post_turn_close_front = False

        self.width = maze_width if maze_width is not None else self.get_parameter("maze_width").get_parameter_value().integer_value
        self.height = maze_height if maze_height is not None else self.get_parameter("maze_height").get_parameter_value().integer_value
        self.cell_size = self.get_parameter("cell_size_m").get_parameter_value().double_value
        # R6: pitch and inner are separate. Default pitch from the parameter (0.365); metadata may override
        # (cell_pitch, or cell_size + wall_thickness). cell_size_m / cell_inner_m only ever set the INNER size.
        self.cell_inner = self.get_parameter("cell_inner_m").get_parameter_value().double_value
        if self.cell_inner == 0.35 and self.cell_size != 0.35:
            self.cell_inner = self.cell_size     # deprecated alias honoured when it was set explicitly
        self.cell_pitch = self.get_parameter("cell_pitch_m").get_parameter_value().double_value
        self._pitch_source = f"parameter cell_pitch_m={self.cell_pitch:.3f}"
        self._pitch_error = ""
        auto_start = self.get_parameter("auto_start").get_parameter_value().bool_value
        meta_path = self.get_parameter("maze_metadata").get_parameter_value().string_value
        meta_goal_cells = None
        meta_start = None
        meta_start_heading = None
        if meta_path:
            with open(meta_path, "r", encoding="utf-8") as fh:
                meta = json.load(fh).get("metadata", {})
            self.height = int(meta["rows"])
            self.width = int(meta["cols"])
            if "cell_size" in meta:
                self.cell_inner = float(meta["cell_size"])
                self.cell_size = self.cell_inner
            if "cell_pitch" in meta:
                self.cell_pitch = float(meta["cell_pitch"])
                self._pitch_source = f"maze_metadata cell_pitch={self.cell_pitch:.3f}"
            elif "cell_size" in meta and "wall_thickness" in meta:
                self.cell_pitch = float(meta["cell_size"]) + float(meta["wall_thickness"])
                self._pitch_source = (
                    f"maze_metadata cell_size {float(meta['cell_size']):.3f} + wall_thickness "
                    f"{float(meta['wall_thickness']):.3f} = {self.cell_pitch:.3f}")
            else:
                # R6 rule: metadata that cannot establish the pitch must never silently fall back to a
                # default: every distance rule (travel ruler, band, folds) would be 4.1% wrong on the car.
                self._pitch_error = (
                    "maze_metadata has neither 'cell_pitch' nor 'cell_size'+'wall_thickness': "
                    "the cell pitch cannot be established (add cell_pitch or pass cell_pitch_m)")
                self._pitch_source = "UNAVAILABLE"
            if meta.get("goal_cells"):
                meta_goal_cells = [tuple(g) for g in meta["goal_cells"]]
            if meta.get("start_cell"):
                meta_start = tuple(meta["start_cell"])
            if meta.get("start_heading") is not None:
                raw_heading = meta["start_heading"]
                # The generator writes the facing as "N"/"E"/"S"/"W" (readable);
                # older/hand-written metadata may use 0..3. Accept both.
                if isinstance(raw_heading, str) and raw_heading.strip().upper() in ("N", "E", "S", "W"):
                    meta_start_heading = ("N", "E", "S", "W").index(raw_heading.strip().upper())
                else:
                    meta_start_heading = int(raw_heading)
        self.state_file = str(self.get_parameter("state_file").value or "")
        self._saved_state = load_state(self.state_file)
        if self._saved_state and not meta_path:
            try:
                saved_geom = MazeGeometry.from_dict(self._saved_state["geometry"])
                if not saved_geom.validate():
                    self.height, self.width = saved_geom.rows, saved_geom.cols
                    self.cell_inner, self.cell_pitch = saved_geom.inner_mm / 1000.0, saved_geom.pitch_mm / 1000.0
                    self._pitch_source = f"saved state {self.state_file}"
            except (KeyError, TypeError, ValueError):
                self._saved_state = None
        if self.cell_pitch <= self.cell_inner or self.cell_pitch > 1.0:
            if not self._pitch_error:
                self._pitch_error = (
                    f"cell pitch {self.cell_pitch:.3f} m is not greater than the inner size "
                    f"{self.cell_inner:.3f} m (wall thickness missing?)")

        self.get_logger().info(
            f"Initializing echomaze_brain_node ({self.height}x{self.width}, "
            f"cell pitch {self.cell_pitch:.3f} m [from {self._pitch_source}], inner {self.cell_inner:.3f} m)")
        self.get_logger().info(
            f"[PROFILE] name={self.profile} flags=far_echo_k0_two_hypothesis={self.far_echo_k0_two_hypothesis},"
            f"total_look_bound={self.total_look_bound},completion_seal_gate={self.completion_seal_gate},"
            f"no_direct_open_to_wall={self.no_direct_open_to_wall},"
            f"reanchor_lateral_verify={self.reanchor_lateral_verify},"
            f"post_turn_close_front={self.post_turn_close_front}"
        )
        if self._pitch_error:
            self.get_logger().error(f"cell pitch NOT established: {self._pitch_error}; Scan will be refused")

        self.cb_group = ReentrantCallbackGroup()

        # Core Components
        self.goal_config = (
            GoalConfig.custom(meta_goal_cells, mode="MICROMOUSE_GOAL")
            if meta_goal_cells else GoalConfig.center_2x2(self.height, self.width)
        )
        self.maze_map = MazeMap(height=self.height, width=self.width)
        configured_start_heading = self.get_parameter("start_heading").get_parameter_value().integer_value
        effective_start_heading = meta_start_heading if meta_start_heading is not None else configured_start_heading
        if effective_start_heading not in range(4):
            raise ValueError(
                "start_heading must be supplied as 0=N, 1=E, 2=S, or 3=W "
                "(or included in maze_metadata); the physical direction at ARM cannot be inferred"
            )
        self.start_pose = Pose(
            r=meta_start[0] if meta_start else self.get_parameter("start_row").get_parameter_value().integer_value,
            c=meta_start[1] if meta_start else self.get_parameter("start_col").get_parameter_value().integer_value,
            heading=Direction(effective_start_heading),
        )
        # Firmware retains this heading frame after a recoverable fault/re-ARM.
        self.arm_heading_reference = self.start_pose.heading
        self._restored_pose = False
        if self._saved_state and not meta_path:
            try:
                sp = self._saved_state["pose"]
                saved_pose = Pose(int(sp["r"]), int(sp["c"]), Direction(int(sp["h"])))
                if 0 <= saved_pose.r < self.height and 0 <= saved_pose.c < self.width:
                    self.start_pose = saved_pose
                    self.arm_heading_reference = Direction(int(self._saved_state.get("arm_ref", int(saved_pose.heading))))
                    self._restored_pose = True
                    self.get_logger().info(
                        f"[STATE] restored saved position ({saved_pose.r},{saved_pose.c}) facing {saved_pose.heading.label}"
                        f" from {self.state_file}")
            except (KeyError, TypeError, ValueError):
                pass
        # Stats/export holder only: ALL planning goes through Navigator.
        self.explorer = Explorer(self.maze_map, self.goal_config, start_pose=self.start_pose)
        # Owner modes (ESCAPE / A_TO_B). `navigator` is None while idle/legacy.
        self.navigator: Optional[Navigator] = None
        self.scan: Optional[ScanExplorer] = None
        self._scan_reason = ""
        self._scan_path = None
        self._scan_pose_needs_realign = False
        self._scan_recentered_cell: Optional[Tuple[int, int]] = None
        self._motion_active = False        # a primitive is in flight (set before the goal is sent, cleared with _last_done_t)
        self._motion_prim = None           # the primitive currently in flight (cut-risk test: HALT never moves)
        # R32 BUG-3: a plain owner stop (agent HALT, /maze/stop, set_mode_manual) raises this so the
        # in-flight mode primitive's wait loop cancels the goal -> the bridge puts a STOP on the wire
        # -> the firmware preempts at once (motors zero, stays ARMED, FAILED(DISARMED_ABORT)).
        # Cleared when consumed and at every mode start; agent motions never read it.
        self._cancel_in_flight = False
        self._scan_k0_stalls: Dict[Tuple[int, int, int], int] = {}   # (r, c, heading) -> k=0 FWD stalls in this scan
        self._scan_far_k0_run = 0                                     # consecutive far-echo k=0 FWDs the ruler could not verify
        self._latest_yaw = None
        self.nav_mode = "MANUAL"
        self.nav_goal: Optional[Tuple[int, int]] = None
        self.fault_reason = ""
        self._belief_pose = self.start_pose   # persists across modes
        self.use_absolute_heading = self.get_parameter("use_absolute_heading").get_parameter_value().bool_value
        self.obs_wait_s = max(1.5, self.get_parameter("obs_wait_s").get_parameter_value().double_value)
        self.turn_heading_check_enabled = bool(self.get_parameter("turn_heading_check_enabled").value)
        self.heading_corrections = 0
        self.resense_attempts = max(1, self.get_parameter("resense_attempts").get_parameter_value().integer_value)
        self._last_reason_code: Optional[int] = None
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.bridge_silent_s = float(gp("bridge_silent_s"))
        self._robot_state_topic_t: Optional[float] = None   # monotonic stamp of the last /robot_state TOPIC message
        self.front_check_enabled = bool(gp("front_check_enabled"))
        self.travel_check_enabled = bool(gp("travel_check_enabled"))
        self._recentre_attempts: Dict[Tuple[int, int, int], int] = {}
        self._expected_fore_aft_offset: Dict[Tuple[int, int, int], float] = {}
        self._clamp_counts: Dict[Tuple[int, int, int], int] = {}
        self._reported_unresolved = ""
        # Travel ruler pitch (R6): self.cell_pitch (parameter or metadata, 0.365 m)
        # - NEVER the 0.35 m inner size. The audit (any-maze REPORT H3, 2026-11-18)
        # measured a 15 mm/cell (4.1%) ruler error when 350 mm was used: partial-travel
        # bands were classified against 350 mm while every navigator distance is 365 mm.
        self.recentre_max_attempts = max(1, int(gp("recentre_max_attempts")))
        self.recentre_max_offset_mm = float(gp("recentre_max_offset_mm"))
        self._scan_recentre_cell: Optional[Tuple[int, int]] = None
        self._scan_recentre_tries: Dict[Tuple[int, int, int], int] = {}
        self._fa = ForeAftUncertainty(
            pivot_sigma_mm=float(gp("fa_pivot_sigma_mm")), reanchor_sigma_mm=float(gp("fa_reanchor_sigma_mm")))
        self.fa_certain_max_sigma_mm = float(gp("fa_certain_max_sigma_mm"))
        self.fa_kalman_enabled = bool(gp("fa_kalman_enabled"))
        self.fa_kalman_motion_sigma_mm = float(gp("fa_kalman_motion_sigma_mm"))
        self.fa_kalman_range_sigma_mm = float(gp("fa_kalman_range_sigma_mm"))
        self.fa_kalman_gate_nis = float(gp("fa_kalman_gate_nis"))
        self._fa_gate_why_key = None      # directed pose of the last "certain withheld" why record (one per pose)
        self.travel_corrections = 0
        self.travel_unverified = 0     # FWDs the range ruler could not judge (no/unstable echo): counted, not guessed
        self.side_post_check_enabled = bool(gp("side_post_check_enabled"))
        self._apply_geometry_params()
        self.graze_downgrades = 0      # side WALL bits downgraded to UNKNOWN by the graze gate
        self.realign_count = 0
        # Manual-driving dead-reckon (2026-11-18): accumulates |v|dt and signed w*dt from
        # /manual/drive since the last trusted pose (realign / navigation start / navigation
        # end). Crossing the invalidate bounds -> _manual_pose_valid=False: the belief cell
        # may be stale and autonomy start must re-anchor or refuse instead of trusting it.
        self._manual_pose_valid = True
        self._manual_ref_pose = self.start_pose
        self._manual_disp_mm = 0.0
        self._manual_rot_deg = 0.0
        self._manual_last_t = time.monotonic()
        self._manual_last_cmd = (0.0, 0.0)   # (v, w) of the previous /manual/drive sample
        self._manual_invalid_log_done = False
        self._manual_invalidate_mm = max(1.0, float(gp("manual_pose_invalidate_mm")))
        self._manual_invalidate_deg = max(1.0, float(gp("manual_pose_invalidate_deg")))
        self._manual_during_autonomy = False
        self._fw_state = ""            # last firmware state seen (/robot_state); "" = unknown
        self._last_done_t = 0.0
        self.front_settle_s = float(gp("front_check_settle_s"))
        self.front_timeout_s = float(gp("front_check_timeout_s"))
        self.front_independent_sample_s = max(0.0, float(gp("front_check_independent_sample_s")))
        self.front_require_samples = bool(gp("front_check_require_samples"))
        self._range_lock = threading.Lock()
        self._front_samples: List[Tuple[float, Optional[float]]] = []   # (monotonic receive time, mm | None=invalid)
        # Raw side ranges for the graze gate (fix 3): keyed "L"/"R", same ring-buffer shape.
        self._side_samples: Dict[str, List[Tuple[float, Optional[float]]]] = {"L": [], "R": []}
        self.front_check_failures = 0
        self._stop_pending = False
        self._reobserve_timeouts = 0
        self._blanking_reobserve_count = 0

        # Operational Stage
        self.stage = "IDLE"  # IDLE, EXPLORING, RETURNING, SPEED_RUN, COMPLETED, FAULT
        self._running = False
        self._closed = False
        self._request_id = 1
        # The autonomy loop and the /agent/motion handler can dispatch at the same time (an agent HALT preempts a
        # running primitive): ids must stay unique, the bridge keys pending primitives by them.
        self._request_id_lock = threading.Lock()
        self._obs_event = threading.Event()
        self._latest_obs: Optional[CellObservation] = None
        self._lock = threading.Lock()
        # /agent/motion: one agent motion at a time, held for the whole request (validate -> primitive -> fold).
        # A second motion is refused; a HALT never waits for it (STOP preempts the primitive in the firmware).
        self._agent_motion_lock = threading.Lock()
        # SCAN explanations are appended while _lock is held at the decision point.
        self._decision_log = []
        self._decision_seq = 0
        # Why-feed (Smart Core V2 L4): every decision ring entry also gets a structured WhyRecord here (the four
        # map edges, sonar readings, pose certainty, the rule that decided). Bounded ring; logging only.
        self._why_feed = WhyFeed(capacity=64)
        # Guards the ring and its sequence: the autonomy thread records between two primitives, outside self._lock.
        # Never taken together with self._lock in the other order (a recorder takes no other lock).
        self._decision_lock = threading.Lock()
        # maze_parts (L2b) of the current map around the robot: recomputed only when an edge state, the robot's
        # cell or the pose trust changes. (fingerprint, cell, trusted) -> (label_parts analysis, describe() output).
        self._parts_cache = None
        # A turn that did not complete (the agent's): the facing is unknown until the owner places the robot
        # (/brain/realign). No autonomous mode may start on it: _reanchor_pose only tests sonar signatures
        # against the STALE heading and would confirm a cell the robot does not really face.
        self._heading_uncertain = False
        # (r, c, side) whose WALL bit the side-graze gate already explained in the decision ring, this scan.
        self._graze_noted: set = set()
        self._ever_armed = False
        # Durable state + automatic resume (state_file / auto_resume parameters).
        self.auto_resume = bool(self.get_parameter("auto_resume").value)
        self.auto_resume_arm_retry_s = float(self.get_parameter("auto_resume_arm_retry_s").value)
        self._last_start: Optional[Tuple[str, list]] = None      # (mode, goals) of the run in progress
        self._resume_request: Optional[Tuple[str, list]] = None  # run interrupted by a link loss, to continue
        self._resume_arm_t = 0.0
        self._link_cut_motion = False     # the link dropped while a move was executing: re-check the pose by sonar
        self._last_saved_snapshot: Optional[dict] = None
        self.resumes = 0
        self.arm_client = self.create_client(Trigger, "/arm", callback_group=self.cb_group)
        self._disarmed_before_first_arm = False
        self._disarmed_after_arm = False
        self._heading_frame_valid = False
        self._heading_frame_error = "waiting for DISARMED state before first ARM"

        # Publishers
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/maze/markers", 10)
        self.pub_state = self.create_publisher(String, "/maze/state", 10)

        # Subscription
        self.sub_cell_obs = self.create_subscription(
            CellObs, "/cell_obs", self._on_cell_obs, 10, callback_group=self.cb_group
        )
        self.sub_range_front = self.create_subscription(
            Range, "/range/front", self._on_range_front, 20, callback_group=self.cb_group
        )
        self.sub_imu = self.create_subscription(
            Imu, "/imu", self._on_imu, 20, callback_group=self.cb_group
        )
        self.sub_range_left = self.create_subscription(
            Range, "/range/left", lambda m: self._on_range_side(m, "L"), 20, callback_group=self.cb_group
        )
        self.sub_range_right = self.create_subscription(
            Range, "/range/right", lambda m: self._on_range_side(m, "R"), 20, callback_group=self.cb_group
        )
        self.sub_robot_state = self.create_subscription(
            String, "/robot_state", self._on_robot_state_topic, 10, callback_group=self.cb_group
        )
        # Manual teleop mirror from the bridge: the ONLY signal that the OPERATOR moved the
        # robot (autonomy primitives never appear here). Zeros end a drive.
        self.sub_manual_drive = self.create_subscription(
            Twist, "/manual/drive", self._on_manual_drive, 20, callback_group=self.cb_group
        )

        # Action Client for Primitive Execution
        self.action_client = ActionClient(
            self, ExecutePrimitive, "/execute_primitive", callback_group=self.cb_group
        )

        # Services
        self.srv_start = self.create_service(Trigger, "/maze/start", self._handle_start, callback_group=self.cb_group)
        self.srv_stop = self.create_service(Trigger, "/maze/stop", self._handle_stop, callback_group=self.cb_group)
        self.srv_solve = self.create_service(Trigger, "/maze/solve", self._handle_solve, callback_group=self.cb_group)
        self.srv_realign = self.create_service(
            Realign, "/brain/realign", self._handle_realign, callback_group=self.cb_group
        )
        self.srv_configure = self.create_service(
            ConfigureMaze, "/brain/configure", self._handle_configure, callback_group=self.cb_group
        )
        # The maze geometry for the bridge (-> firmware SET_GEOMETRY) and late joiners: latched (transient local).
        self.pub_geometry = self.create_publisher(
            String, "/maze/geometry",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._publish_geometry()
        self.srv_autonomy = self.create_service(
            SetAutonomy, "/autonomy/set", self._handle_set_autonomy, callback_group=self.cb_group
        )
        self.srv_agent_motion = self.create_service(
            AgentMotion, "/agent/motion", self._handle_agent_motion, callback_group=self.cb_group
        )

        # Periodic Map & State Publishing Timer (2 Hz)
        self.timer_pub = self.create_timer(0.5, self._publish_telemetry_state, callback_group=self.cb_group)
        # Durable state + automatic resume (2 Hz)
        if self.auto_resume and self._saved_state and self._restored_pose and self._saved_state.get("mission"):
            m = self._saved_state["mission"]
            self._resume_request = (str(m["mode"]), list(m.get("goals") or []))
            self.stage = "RECONNECTING"
            self.fault_reason = "restarted during a run: it continues by itself when the car is ready"
        self.timer_state = self.create_timer(0.5, self._state_tick, callback_group=self.cb_group)

        # Worker Thread for Exploration Loop
        self.worker_thread = threading.Thread(target=self._autonomy_loop, daemon=True, name="brain_autonomy")
        self.worker_thread.start()

        if auto_start:
            with self._lock:
                self._start_navigation("MICROMOUSE", self.goal_config.target_cells)

    def stop_background(self, timeout_s: float = SHUTDOWN_JOIN_S) -> bool:
        """Stop the autonomy thread and wait for it. -> True when it has exited.

        Must run BEFORE the executor shuts down and the node is destroyed: the thread uses the action client,
        the publishers and rclpy.ok(). Left running (it is a daemon), it was still inside rclpy when the
        interpreter finalised and the context was torn down under it: SIGSEGV on SIGTERM (e2e_down, 2026-12-01).
        _closed also ends any primitive wait at once and refuses new primitives, so nothing is sent while the
        node shuts down."""
        self._closed = True
        self._running = False
        self._obs_event.set()
        t = getattr(self, "worker_thread", None)
        if t is None or t is threading.current_thread():
            return True
        t.join(timeout_s)
        return not t.is_alive()

    def destroy_node(self):
        self.stop_background()
        super().destroy_node()

    def _next_request_id(self) -> int:
        with self._request_id_lock:
            req = self._request_id
            self._request_id = (self._request_id + 1) & 0xFFFF
            if self._request_id == 0:
                self._request_id = 1
        return req

    def _wait_motion_settled(self, timeout_s: float = 0.5) -> bool:
        """Batch-6 RCA P5: CELL_OBS is sent by the firmware at DONE and can be processed before the worker thread has
        returned from the primitive and stamped ``_last_done_t``. ``since`` would then be the PREVIOUS primitive's end and
        the look would be built from samples taken while the robot was still moving / facing the previous heading. Wait
        (bounded) until the in-flight primitive has been stamped."""
        deadline = time.monotonic() + timeout_s
        while self._motion_active and time.monotonic() < deadline:
            time.sleep(0.005)
        return not self._motion_active

    def _on_cell_obs(self, msg: CellObs):
        self._wait_motion_settled(0.5)
        self._wait_fresh_front_sample(0.6)
        with self._lock:
            since = self._last_done_t
            # Map ROS CellObs to core CellObservation
            # walls bitmask: Bit0=Left, Bit1=Front, Bit2=Right
            # Bits 0..2 = wall present (L, F, R). Bits 3..5 = side UNKNOWN (UNKNOWN_LEFT/FRONT/RIGHT) (median filter could not
            # decide): no evidence, never recorded. Pose in the message is ignored (see below).
            def side(wall_bit: int, unknown_bit: int, rel: Optional[str] = None):
                if msg.walls & unknown_bit:
                    return None
                is_wall = bool(msg.walls & wall_bit)
                # Graze gate (fix 3): a WALL side bit whose RAW side range says the echo is
                # farther than side_graze_max_mm is a corner-post graze from beyond this
                # cell's edge, not this cell's wall: UNKNOWN, no evidence (counted).
                if is_wall and rel is not None and self.side_graze_max_mm > 0:
                    mm = self._recent_side_mm(rel, since=since)
                    if mm is not None and mm > self.side_graze_max_mm:
                        self.graze_downgrades += 1
                        self.get_logger().info(
                            f"side-graze gate: {rel} WALL bit downgraded (raw {mm:.0f} mm "
                            f"> {self.side_graze_max_mm:.0f} mm)")
                        self._note_graze(rel, mm)
                        return None
                return is_wall

            # Head-on front wall classification (batch-7 RCA A2, design question Q5): ONE band for SCAN looks, from the
            # robot geometry (FrontBandParams). A centred robot reads ~45 mm (adjacent wall) or ~410 mm (the next one);
            # readings in between (105..350 mm) mean the robot is NOT where the map thinks (a 239 mm echo was "open" in
            # A2 with the robot 171 mm ahead of the cell centre): record no look, request a re-centre. The physical
            # HC-SR04 deadzone (<= 20 mm) can never promote to OPEN either.
            band = self.band_params
            min_valid_mm = band.dead_max_mm

            def front_side():
                mm = self._recent_front_mm(since=since)
                if mm is not None and classify_front_reading(mm, band) == FrontClass.AMBIGUOUS:
                    self.get_logger().info(
                        f"[SCAN] front {mm:.0f} mm is in the pose-ambiguous band ({band.wall_max_mm:.0f}..{band.open_min_mm:.0f} mm): "
                        f"implied fore-aft offset {fold_offset_mm(mm, band):+.0f} mm, no front look recorded")
                    return None
                # 1. If firmware reported UNKNOWN_FRONT (0x10) because its median filter could not decide:
                # resolve from fresh settled front range geometry if available.
                if msg.walls & 0x10:
                    if mm is not None and mm > min_valid_mm:
                        if mm <= band.wall_max_mm:
                            return True   # adjacent wall (reads ~43-50 mm)
                        return False      # beyond the band (>= open_min): the next wall or farther
                    return None           # unresolved (2nd look needed)

                # 2. Firmware made an unambiguous decision (msg.walls & 0x02):
                is_wall = bool(msg.walls & 0x02)
                if not is_wall:
                    # Physical deadband (<= 20 mm) cannot promote to OPEN
                    front_st = self._recent_front_state(since=since)
                    if front_st is not None:
                        if front_st[1] is not None and front_st[1] <= min_valid_mm:
                            return None   # obstacle deadband
                        if front_st[0] == "blind":
                            return None   # BLIND != CLEAR: requires probe / re-look
                return is_wall

            # The brain's tracker is the ONLY pose source: msg.cell_x/cell_y are ignored. Walls are
            # robot-relative and get rotated into world N/E/S/W by the Navigator using the tracker
            # heading. msg.heading is only used when use_absolute_heading is enabled.
            obs = CellObservation(
                walls={"L": side(0x01, 0x08, "L"), "F": front_side(), "R": side(0x04, 0x20, "R")},
                pose=None,
                confidence=1.0,
                heading=heading_from_arm_reference(self.arm_heading_reference, msg.heading),
                # Confirm-exit fix (2026-11-19, matrix s_mix_run2_003126): the wall bits map
                # BOTH a blind channel (the measured outside signature: no echo at all) and a
                # valid-but-far echo (structure down a corridor / past the doorway, e.g. a
                # left reading of 815 mm at the exit cell) to "no wall". The exit confirmation
                # must only count the blind case as outside, so give it the raw echo evidence.
                side_echo=(self._recent_side_mm("L", since=since) is not None,
                           self._recent_side_mm("R", since=since) is not None),
                side_states=(self._recent_side_state("L", since=since),
                             self._recent_side_state("R", since=since)),
                side_mm=(self._recent_side_mm("L", since=since),
                         self._recent_side_mm("R", since=since)),
                front_state=self._recent_front_state(since=since),
            )
            # R2: at-rest side echoes inside the corridor band measure the LATERAL offset directly
            # (they are what the firmware's lateral PD and the graze gate consume); sigma_lat resets.
            side_lm = self._recent_side_mm("L", since=since)
            side_rm = self._recent_side_mm("R", since=since)
            self._fa.on_side_echo(any(v is not None and 0.0 < v <= 220.0 for v in (side_lm, side_rm)))

            with self._range_lock:
                since_samples = [v for t, v in self._front_samples if t >= since]
            obs.fw_walls = int(msg.walls)
            obs.since_age_s = float(time.monotonic() - since)
            obs.front_samples = len(since_samples)
            obs.front_valid = sum(v is not None for v in since_samples)
            obs.front_stable = (
                _stable_median(since_samples, self.travel_params) is not None
                if since_samples else None
            )

            self._arbitrate_look_heading(obs)
            self.get_logger().info(format_look(
                msg.walls, obs, since_age_s=obs.since_age_s, front_samples=obs.front_samples,
                front_valid=obs.front_valid))
            self._latest_obs = obs
            self._obs_event.set()

    def _on_imu(self, msg: Imu):
        q = msg.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if math.isfinite(yaw):
            self._latest_yaw = (time.monotonic(), yaw)

    def _on_range_front(self, msg: Range):
        """Telemetry front sonar. inf/nan/out-of-range = invalid (no echo) -> stored as None."""
        r = float(msg.range)
        ok = math.isfinite(r) and msg.min_range <= r < (msg.max_range if msg.max_range > 0 else math.inf)
        with self._range_lock:
            self._front_samples.append((time.monotonic(), r * 1000.0 if ok else None))
            del self._front_samples[:-50]

    def _on_range_side(self, msg: Range, rel: str):
        """Telemetry side sonar (rel = "L" | "R"); same validity rule as the front."""
        r = float(msg.range)
        ok = math.isfinite(r) and msg.min_range <= r < (msg.max_range if msg.max_range > 0 else math.inf)
        with self._range_lock:
            buf = self._side_samples[rel]
            buf.append((time.monotonic(), r * 1000.0 if ok else None))
            del buf[:-50]

    def _recent_side_mm(self, rel: str, window_s: float = 1.2, *, since: float = 0.0) -> Optional[float]:
        """Median raw side range over the last ``window_s`` seconds (valid samples only).
        None when there is no valid sample: the caller keeps the firmware's wall bit."""
        with self._range_lock:
            buf = self._side_samples[rel]
            threshold = max(time.monotonic() - window_s, since)
            vals = [v for t, v in buf if t >= threshold and v is not None]
        if not vals:
            return None
        vals.sort()
        n = len(vals)
        return vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])

    def _recent_side_state(self, rel: str, window_s: float = 1.2, *, since: float = 0.0):
        """Raw side channel as a SonarState for the bounded exit rule (requirement B):
        ("echo", median_mm) | ("blind", None) = samples arrived, none valid | None = no
        sample in the window (telemetry gap - NOT blind)."""
        with self._range_lock:
            buf = self._side_samples[rel]
            now = time.monotonic()
            recent = [v for t, v in buf if t >= max(now - window_s, since)]
        if not recent:
            return None
        vals = [v for v in recent if v is not None]
        if not vals:
            return ("blind", None)
        vals.sort()
        n = len(vals)
        med = vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
        if med <= 20.0:  # physical HC-SR04 dead zone <= 20 mm (robot_config.h:131)
            return ("blind", None)
        return ("echo", med)

    def _recent_front_state(self, window_s: float = 1.2, *, since: float = 0.0):
        """Raw front channel as a SonarState (same semantics as _recent_side_state)."""
        with self._range_lock:
            now = time.monotonic()
            recent = [v for t, v in self._front_samples if t >= max(now - window_s, since)]
        if not recent:
            return None
        vals = [v for v in recent if v is not None]
        if not vals:
            return ("blind", None)
        vals.sort()
        n = len(vals)
        med = vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
        return ("echo", med)

    def _recent_front_mm(self, window_s: float = 1.2, *, since: float = 0.0) -> Optional[float]:
        """Median raw front range over the last window_s seconds (valid samples only);
        None when there is no valid sample. Re-anchor signature evidence."""
        with self._range_lock:
            now = time.monotonic()
            threshold = max(now - window_s, since)
            vals = [v for t, v in self._front_samples if t >= threshold and v is not None]
        if not vals:
            return None
        vals.sort()
        n = len(vals)
        return vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])

    def _wait_fresh_front_sample(self, timeout_s: float = 0.6) -> bool:
        """Wait boundedly for at least one fresh front sample with t >= self._last_done_t."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._range_lock:
                if any(t >= self._last_done_t for t, _ in self._front_samples):
                    return True
            time.sleep(0.02)
        with self._range_lock:
            return any(t >= self._last_done_t for t, _ in self._front_samples)

    def _wait_fresh_side_sample(self, timeout_s: float = 0.6) -> bool:
        """Wait boundedly for at least one fresh side sample on L and R with t >= self._last_done_t."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._range_lock:
                l_ok = any(t >= self._last_done_t for t, _ in self._side_samples.get("L", []))
                r_ok = any(t >= self._last_done_t for t, _ in self._side_samples.get("R", []))
                if l_ok and r_ok:
                    return True
            time.sleep(0.02)
        with self._range_lock:
            l_ok = any(t >= self._last_done_t for t, _ in self._side_samples.get("L", []))
            r_ok = any(t >= self._last_done_t for t, _ in self._side_samples.get("R", []))
            return l_ok and r_ok

    # -- manual-driving dead-reckon -----------------------------------------------------------------
    def _on_manual_drive(self, msg: Twist):
        """Integrate the manual teleop mirror into the dead-reckon accumulator.

        The bridge publishes the operator's commanded (v, w), zeros included (they end a
        drive). The PREVIOUS command was active for the elapsed dt; a single command can
        never outlive its firmware lease (~350 ms), so dt is capped per sample: a lost stop
        message or an idle gap cannot fabricate displacement. Crossing the invalidate
        bounds marks the belief cell untrusted: the Recover/Place panel must not prefill
        it, and the next autonomy start must re-anchor or refuse (owner complaint
        2026-11-18: prefill (0,0) while the car really stood at (3,0) after manual driving)."""
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        now = time.monotonic()
        with self._lock:
            dt = min(max(now - self._manual_last_t, 0.0), 0.4)   # firmware lease bound
            v_prev, w_prev = self._manual_last_cmd
            self._manual_last_t = now
            self._manual_last_cmd = (v, w)
            if dt <= 0.0:
                return
            self._manual_disp_mm += abs(v_prev) * dt * 1000.0
            self._manual_rot_deg += math.degrees(w_prev) * dt
            if self.navigator is not None and self._running:
                # Autonomy start also sends a zero-wheel command to stop teleop.
                # It invalidates nothing unless a nonzero command was active or arrived.
                if v or w or v_prev or w_prev:
                    self._manual_during_autonomy = True
                return
            if self._manual_pose_valid and (
                    self._manual_disp_mm >= self._manual_invalidate_mm
                    or abs(self._manual_rot_deg) >= self._manual_invalidate_deg):
                self._manual_pose_valid = False
                if not self._manual_invalid_log_done:
                    self._manual_invalid_log_done = True
                    self.get_logger().info(
                        f"manual driving invalidated the pose belief (dead-reckoned "
                        f"{self._manual_disp_mm:.0f} mm, {self._manual_rot_deg:.0f} deg since "
                        f"({self._manual_ref_pose.r},{self._manual_ref_pose.c})); autonomy start "
                        "will re-anchor or refuse, Recover/Place will not prefill"
                    )

    def _manual_pose_rebase(self, pose: Pose, keep_invalid: bool = False):
        """Caller holds self._lock. Trust `pose` again and restart the dead-reckon from it.
        keep_invalid: the pose is the best estimate but was manually perturbed (takeover)."""
        self._manual_ref_pose = pose
        self._manual_disp_mm = 0.0
        self._manual_rot_deg = 0.0
        self._manual_pose_valid = not keep_invalid
        self._manual_invalid_log_done = False
        self._manual_during_autonomy = False

    def _collect_front_samples(self, after: float, need: Optional[int] = None, timeout_s: Optional[float] = None) -> List[Optional[float]]:
        """The next ``samples`` readings received strictly after monotonic time ``after`` (waits <= timeout)."""
        need = need or self.front_params.samples
        end = time.monotonic() + (self.front_timeout_s if timeout_s is None else timeout_s)
        with self._range_lock:
            last = self._front_samples[-1][0] if self._front_samples else None
        if last is None or time.monotonic() - last > 1.0:
            return []              # telemetry stream is dead: do not stall navigation waiting for it
        while time.monotonic() < end:
            with self._range_lock:
                fresh = _independent_range_values(
                    self._front_samples, after, self.front_independent_sample_s, need)
            if len(fresh) >= need:
                return fresh
            time.sleep(0.02)
        with self._range_lock:
            return _independent_range_values(
                self._front_samples, after, self.front_independent_sample_s, need)

    def _pre_fwd_samples(self) -> List[Optional[float]]:
        """Front readings of the robot AT REST before a FWD: wait settle_s after the previous
        primitive, then collect fresh readings taken strictly while resting. Empty when stream silent."""
        now = time.monotonic()
        settled_at = self._last_done_t + self.front_settle_s
        if now < settled_at:
            time.sleep(settled_at - now)
        return self._collect_front_samples(time.monotonic(), timeout_s=0.8)

    def _front_history(self, window_s: float = 2.0) -> List[Optional[float]]:
        """Front readings (None = invalid) of the last ``window_s`` seconds in time order, INCLUDING the ones taken before
        the primitive ended: the close-then-invalid rule needs the approach, not just the settled tail."""
        with self._range_lock:
            now = time.monotonic()
            return [v for t, v in self._front_samples if t >= now - window_s]

    def _post_fwd_samples(self) -> List[Optional[float]]:
        time.sleep(self.front_settle_s)                       # let the robot settle after DONE
        return self._collect_front_samples(time.monotonic())

    def _front_verdict(self, nav, samples: List[Optional[float]]) -> Tuple[FrontVerdict, str]:
        """INCONSISTENT / CONSISTENT / NO_DATA (nothing to compare) / NO_SAMPLES (telemetry missing)."""
        with self._lock:
            expect = nav.expected_front_wall()
        verdict, detail = check_front(samples, expect, self.front_params, history=self._front_history())
        if verdict == FrontVerdict.TOO_CLOSE:
            # Batch-7 RCA A3: close approach followed by no echo = nose in the sonar dead zone, not a lost pose. The
            # move is accepted; the next turn's firmware back-off (invalid-front gate) pulls the nose out.
            self.get_logger().warn(f"[SCAN] {detail}; pose kept, next turn backs off")
        if verdict == FrontVerdict.NO_SAMPLES:
            self.get_logger().warn(f"front check: {detail}")
            if not self.front_require_samples:
                return FrontVerdict.NO_DATA, detail            # explicit opt-out only
        return verdict, detail

    def _fault_position(self, nav, reason: str, detail: str) -> bool:
        with self._lock:
            latched = not nav.done
            if latched:
                nav.fail_position_uncertain(reason)
                nav.fault_detail = f"{reason}: {detail}"    # the run-end record carries the measurements
                self.get_logger().error(f"{reason}: {detail}")
                self._finish_navigation(nav)
        return False

    def _note_graze(self, rel: str, mm: float) -> None:
        """Caller holds self._lock. The side-graze gate dropped a WALL bit: one record per cell and side per
        scan (it fires on every look at a grazed edge, and the ring must stay readable)."""
        try:
            pose = self._belief_pose
            key = (pose.r, pose.c, rel)
            if key in self._graze_noted:
                return
            self._graze_noted.add(key)
            self._record_decision(
                "WALL_BIT_DROPPED", "SIDE_GRAZE_GATE",
                f"{rel} WALL bit not recorded: the raw side echo ({mm:.0f} mm) is beyond the side-graze limit "
                f"({self.side_graze_max_mm:.0f} mm), a corner-post graze rather than this cell's wall; the edge stays unknown",
                pose, mode=self.nav_mode, decided_by="rule:side_graze_gate", maze_map=self.maze_map)
        except Exception as exc:  # noqa: BLE001 - a record must never stop the loop that observed
            self._why_warn("SIDE_GRAZE_GATE", exc)

    def _scan_fwd_contradicts_map(self, nav, pre: List[Optional[float]]) -> bool:
        """Batch-6 RCA P5: refuse to start a SCAN FWD whose at-rest front ruler says WALL while the map says OPEN.

        A stable valid echo inside the wall band (``band_params.wall_max_mm``, the band ``front_side`` uses) cannot be the
        far wall of an open edge. The edge is demoted to UNKNOWN (evidence dropped) so the next looks decide it again;
        the firmware's own FRONT_IMMEDIATE_OBSTACLE gate stays the last line of defence. Never invents a wall.

        Batch-7 RCA A2: a stable echo in the POSE-AMBIGUOUS band (neither wall nor open) refuses the move as well and
        requests a bounded fore-aft re-centre; with ``sigma_fa`` above its re-anchor level a measurable offset
        (>= 25 mm) is re-anchored before the FWD. True = nothing moved, the next tick re-senses.
        """
        scan = getattr(nav, "scan", None)
        if scan is None or len(pre) < self.front_params.samples:
            return False
        pre_mm = _stable_median(pre, self.travel_params)
        if pre_mm is None:
            return False
        band = self.band_params
        pose = nav.pose
        cls = classify_front_reading(pre_mm, band)
        if cls == FrontClass.AMBIGUOUS:
            # Batch-7 RCA A2 (239 mm "open" at +171 mm): never FWD on a reading that is neither wall nor open. Re-centre
            # (bounded), the next tick re-senses and re-decides; a failed re-centre ends in a position-uncertain fault.
            offset = fold_offset_mm(pre_mm, band)
            key = (pose.r, pose.c, int(pose.heading))
            self.get_logger().warn(
                f"[SCAN] FWD refused: front {pre_mm:.0f} mm is in the pose-ambiguous band "
                f"({band.wall_max_mm:.0f}..{band.open_min_mm:.0f} mm), implied fore-aft offset {offset:+.0f} mm")
            self._request_fore_aft_recentre(
                nav, pre_mm,
                why=f"FWD refused: the front echo {pre_mm:.0f} mm is neither a wall nor open, the robot is "
                    f"{offset:+.0f} mm off the cell centre")
            if self._clamp_counts.get(key, 0) >= self.recentre_max_attempts:
                exhausted = f"{self._clamp_counts[key]} clamp attempts did not clear the ambiguous front reading"
                self._fault_position(nav, "position uncertain: fore-aft re-centre failed", f"front {pre_mm:.0f} mm: {exhausted}")
            return True
        with self._lock:
            state, conf = nav.map.get_wall(pose.r, pose.c, pose.heading)
            if state != WallState.OPEN or conf < 0.8 or cls != FrontClass.WALL:
                contradicted = False
            else:
                contradicted = True
                scan.demote_open_edge(pose.r, pose.c, pose.heading)
        if not contradicted:
            f = fold_offset_mm(pre_mm, band)
            key = (pose.r, pose.c, int(pose.heading))
            if (self._fa.needs_reanchor and pre_mm <= 600.0 and abs(f) >= 25.0
                    and self._clamp_counts.get(key, 0) == 0):
                # sigma_fa says the pivots may have moved the robot and the wall in front measures it: re-anchor first.
                self.get_logger().info(
                    f"[SCAN] sigma_fa={self._fa.sigma_mm:.0f} mm >= {self._fa.reanchor_sigma_mm:.0f} mm and the front echo "
                    f"{pre_mm:.0f} mm implies {f:+.0f} mm: re-anchoring before the FWD")
                if self._request_fore_aft_recentre(
                    nav, pre_mm,
                    why=f"FWD refused: the pivots may have moved the robot (fore-aft sigma {self._fa.sigma_mm:.0f} mm) "
                        f"and the front echo measures {f:+.0f} mm"):
                    return True
            return False
        self.get_logger().warn(
            f"[SCAN] FWD refused: front reads {pre_mm:.0f} mm (<= {band.wall_max_mm:.0f} mm wall band) but edge "
            f"({pose.r},{pose.c}) {pose.heading.label} is mapped OPEN; edge demoted to UNKNOWN, re-looking")
        self._why("FWD_REFUSED", "EDGE_DEMOTED",
                  f"front reads {pre_mm:.0f} mm (a wall) but edge ({pose.r},{pose.c}) {pose.heading.label} is mapped OPEN: "
                  f"the map lost trust in that edge (demoted to UNKNOWN), no move, re-looking", nav,
                  decided_by="rule:travel_ruler", acoustic=AcousticEvidence(front_mm=pre_mm, front_state="echo"))
        return True

    def _side_check_now(self, nav, since: float = 0.0):
        """Map-aware centring check on the CURRENT side ranges at the committed pose (True/False/None).
        ``since``: ignore side samples older than this monotonic time (e.g. taken in another orientation)."""
        pose = nav.pose
        gap = (self.cell_inner - float(getattr(self, "chassis_width", 0.15))) * 500.0
        return centred_side_ranges(
            self._recent_side_mm("L", since=since), self._recent_side_mm("R", since=since), gap,
            _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_left())),
            _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_right())))

    def _fa_allows_certain(self) -> bool:
        """Side ranges measure the LATERAL axis; they may only speak for the whole pose while the fore-aft p90 error is
        under fa_certain_max_sigma_mm (R34, replay 1795815650 seed 944486: sigma_fa 182 mm after an unanchored FWD and
        pivots, the pose re-marked certain from centred sides, the next head-on look written certain about the wrong cell)."""
        return self._fa.sigma_mm < self.fa_certain_max_sigma_mm

    def _withhold_certain(self, nav, what: str, pose=None) -> None:
        """Centred side ranges with sigma_fa at/above fa_certain_max_sigma_mm: the pose stays uncertain and the re-centre /
        re-anchor paths fix fore-aft against the next near wall. One why record per directed pose (``pose`` = the pose
        the certainty is about when nav.pose is not committed yet: the post-turn block)."""
        sigma, gate = self._fa.sigma_mm, self.fa_certain_max_sigma_mm
        self.get_logger().info(
            f"[POSE] certain withheld: {what} but sigma_fa={sigma:.0f} mm >= {gate:.0f} mm (fa_certain_max_sigma_mm)")
        about = pose or nav.pose
        key = (about.r, about.c, int(about.heading))
        if self._fa_gate_why_key == key:
            return
        self._fa_gate_why_key = key
        self._why("POSE_CERTAINTY", "WITHHELD",
                  f"{what} but sigma_fa={sigma:.0f} mm >= {gate:.0f} mm: the fore-aft offset may reach a quarter of "
                  f"the cell pitch, so the pose stays uncertain until a front echo re-anchors it",
                  nav, pose=pose, decided_by="rule:fore_aft_sigma_gate")

    def _try_lateral_recentre(self, nav) -> bool:
        """Lateral re-centre (pivot-slide recovery, internal research notes): turn toward the ADJACENT side wall, fore-aft
        RECENTRE against it, turn back. Net heading change is zero, so the two turns are NOT committed to the navigator
        (nav.pose stays as it was - they are one in-place correction, like the firmware's own post-turn re-centre).
        Bounded: once per cell visit, <= 2 per cell per scan. Never faults: every precondition is checked first.
        MUST be called WITHOUT self._lock held (the primitive path re-takes it). True = manoeuvre executed."""
        pose = nav.pose
        cell = (pose.r, pose.c)
        if getattr(self, "_lateral_visit_cell", None) == cell:
            return False
        counts = self.__dict__.setdefault("_lateral_counts", {})
        if counts.get(cell, 0) >= 2:
            return False
        gap = (self.cell_inner - float(getattr(self, "chassis_width", 0.15))) * 500.0
        left, right = self._recent_side_mm("L"), self._recent_side_mm("R")
        est = lateral_offset_mm(left, right, gap,
                                _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_left())),
                                _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_right())),
                                pitch_mm=self.cell_pitch * 1000.0 if self.cell_pitch < 5 else self.cell_pitch)
        if est is None:
            return False
        d, side = est
        self._lateral_visit_cell = cell
        counts[cell] = counts.get(cell, 0) + 1
        there, back = ((Primitive.TURN_L90, Primitive.TURN_R90) if side == "L" else (Primitive.TURN_R90, Primitive.TURN_L90))
        what = f"lateral offset {d:+.0f} mm toward {side} (L={left} mm, R={right} mm): turn to the side wall, re-centre, turn back"
        self.get_logger().info(f"[POSE] lateral re-centre: lateral_mm={d:+.0f} side={side} L={left} R={right}")
        ok = self._execute_primitive_detail(there, 1, scan_motion=True)[0]
        result = "turn failed"
        if ok:
            time.sleep(self.front_settle_s)
            self._wait_fresh_front_sample(0.6)
            # Only echoes since the turn ended: older ones were taken facing the previous way (another wall).
            front_mm = self._recent_front_mm(since=self._last_done_t)
            if (front_mm is not None and front_mm <= 600.0
                    and classify_front_reading(front_mm, self.band_params) != FrontClass.DEAD
                    and abs(fold_offset_mm(front_mm, self.band_params)) <= self.recentre_max_offset_mm):
                rc = self._execute_primitive_detail(Primitive.RECENTRE, 0, scan_motion=True)[0]
                result = f"recentred on {front_mm:.0f} mm" if rc else "recentre did not complete"
            else:
                result = f"no usable wall after the turn (front={front_mm})"
            ok = self._execute_primitive_detail(back, 1, scan_motion=True)[0]
            if not ok:
                result += "; turn back FAILED"
        if not ok:
            # The heading may now differ from nav.pose: never guess - position uncertain (honest, no motion).
            self._why("LATERAL_RECENTER", "FAILED", f"{what}: {result}", nav, decided_by="rule:lateral_recentre")
            return self._fault_position(nav, "position uncertain: lateral re-centre turn failed", result) or True
        time.sleep(self.front_settle_s)
        self._wait_fresh_front_sample(0.6)
        self._wait_fresh_side_sample(0.6)
        # R34 (APPROVED-FIX site 6): the manoeuvre re-centres LATERALLY (its RECENTRE runs against the side wall), so
        # the side ranges after it say nothing about fore-aft: certain only under the fore-aft sigma gate, like every
        # other promotion from side ranges.
        # Side ranges since the turn back only: those taken while turned sideways measured front/back walls.
        centred = self._side_check_now(nav, since=self._last_done_t) is True
        nav.pose_certain = centred and self._fa_allows_certain()
        if centred and not nav.pose_certain:
            self._withhold_certain(nav, "side ranges centred")
        self.get_logger().info(f"[POSE] lateral re-centre result: {result}; certain={nav.pose_certain}")
        self._why("LATERAL_RECENTER", "DONE", f"{what}: {result}; pose {'certain' if nav.pose_certain else 'uncertain'} "
                  f"against the side ranges", nav, decided_by="rule:lateral_recentre")
        return True

    def _recentre_bound_for_pose(self, pose: Pose, front_mm: Optional[float] = None, *, consume: bool = False) -> float:
        """Bound is recentre_max_offset_mm (60 mm) by default; ruler-matched or AMBIGUOUS-band readings
        permit bounded multi-step creeping (each step <= recentre_max_offset_mm, re-sensed between steps)
        within the firmware 120 mm backstop."""
        key = (pose.r, pose.c, int(pose.heading))
        expected = self._expected_fore_aft_offset.pop(key, None) if consume else self._expected_fore_aft_offset.get(key)
        step_bound = self.recentre_max_offset_mm
        if expected is not None and front_mm is not None:
            f = fold_offset_mm(front_mm, self.band_params)
            if abs(f - expected) <= 40.0:
                if consume:
                    self.get_logger().info(
                        f"[SCAN] fore-aft re-centre: offset {f:+.0f} mm matches ruler expectation {expected:+.0f} mm "
                        f"(|diff|={abs(f - expected):.0f} mm <= 40 mm)")
                return max(step_bound, 120.0)
            return step_bound
        if front_mm is not None and classify_front_reading(front_mm, self.band_params) == FrontClass.AMBIGUOUS:
            multi_cap = min(max(step_bound, step_bound * self.recentre_max_attempts), 120.0)
            return max(step_bound, multi_cap)
        return step_bound

    def _front_guard_state(self, since_t: float) -> Tuple[Optional[float], bool]:
        """Min valid front range since the last primitive (or _recent_front_mm fallback for mocks) and blanking flag."""
        with self._range_lock:
            recent = [v for t, v in self._front_samples if t >= since_t]
            vals = [v for v in recent if v is not None]
        if vals:
            raw_min: Optional[float] = min(vals)
        elif recent:
            raw_min = None
        else:
            raw_min = self._recent_front_mm()
        blanking_active = self._blanking_reobserve_count > 0 or (raw_min is not None and raw_min <= 20.0)
        return raw_min, blanking_active

    def _fresh_post_recentre_front_mm(self, since_t: float) -> Optional[float]:
        """Median of valid front samples taken strictly after ``since_t``; falls back to _recent_front_mm for tests."""
        with self._range_lock:
            recent = [v for t, v in self._front_samples if t >= since_t]
            vals = [v for v in recent if v is not None]
        if vals:
            vals.sort()
            n = len(vals)
            return vals[n // 2] if n % 2 else 0.5 * (vals[n // 2 - 1] + vals[n // 2])
        if recent:
            return None
        return self._recent_front_mm()

    def _request_fore_aft_recentre(self, nav, front_mm: float, why: str = "") -> bool:
        """Brain-requested fore-aft re-centre against the front wall (design question Q4). True = executed.

        Preconditions: a valid, stable front echo (the caller's median) whose lattice fold |f| is within
        the effective bound (<= recentre_max_offset_mm per step, multi-step capped by the firmware 120 mm
        backstop for AMBIGUOUS-band or ruler-matched readings). Re-senses between steps and repeats while
        |offset| shrinks and remains uncentred, up to recentre_max_attempts total attempts per directed pose.
        A failure never guesses a pose: position-uncertain.
        ``why`` (the decision that asked for it) opens the one record this leaves in the decision ring."""
        pose = nav.pose
        key = (pose.r, pose.c, int(pose.heading))
        done = self._recentre_attempts.get(key, 0)
        f = fold_offset_mm(front_mm, self.band_params)
        bound = self._recentre_bound_for_pose(pose, front_mm, consume=True)
        lead = f"{why}: " if why else ""
        echo = f"front echo {front_mm:.0f} mm implies a fore-aft offset of {f:+.0f} mm"

        if abs(f) > bound:
            # Unsupported clamp (beyond firmware max capacity): never drive it and never fault the scan directly.
            # Hand control to the navigator's provisional/Markov path. Count clamps per pose.
            self._clamp_counts[key] = self._clamp_counts.get(key, 0) + 1
            nav.pose_provisional = True
            nav.pose_certain = False
            nav.clamped_recentre_looks = 1
            if getattr(nav, "scan", None) is not None:
                nav.scan.clamped_recentre_looks = 1
                nav.scan.pose_provisional = True
            if hasattr(nav, "_exhaustion_fallback_active"):
                nav._exhaustion_fallback_active = False
            self.get_logger().warn(
                f"[SCAN] re-centre clamp (attempt {self._clamp_counts[key]}): front {front_mm:.0f} mm implies "
                f"fore-aft offset {f:+.0f} mm > {bound:.0f} mm bound; no motion, pose provisional; "
                f"handing control to Markov recovery")
            self._why("RECENTER_CLAMP", "PROVISIONAL",
                      f"{lead}{echo}, beyond the {self.recentre_max_offset_mm:.0f} mm bound (clamp {self._clamp_counts[key]}): no motion, "
                      f"pose provisional, Markov recovery decides", nav, decided_by="rule:recentre_bound",
                      acoustic=AcousticEvidence(front_mm=front_mm, front_state="echo"))
            return False

        if done >= self.recentre_max_attempts:
            nav.pose_provisional = True
            exhausted = f"{done} re-centre attempts did not clear the ambiguous front reading"
            self._fault_position(nav, "position uncertain: fore-aft re-centre failed", f"front {front_mm:.0f} mm: {exhausted}")
            return False

        step_cap = max(1, int(min(round(self.recentre_max_offset_mm), 120)))
        cur_front = front_mm
        cur_f = f
        ok = False
        reason = ""
        first_attempt = done
        attempts_used = done
        clean_fa_post = False
        was_clamped = (
            self._clamp_counts.get(key, 0) > 0
            or getattr(nav, "clamped_recentre_looks", 0) > 0
        )

        for step_idx in range(self.recentre_max_attempts - done):
            attempts_used = done + step_idx + 1
            self._recentre_attempts[key] = attempts_used
            step_cls = classify_front_reading(cur_front, self.band_params)
            # Keep param=0 on an initial small (<= recentre_max_offset_mm) non-ambiguous step so existing unit
            # spy assertions hold; pass step_cap (<= recentre_max_offset_mm <= 120) for AMBIGUOUS or multi-step moves.
            step_param = (
                step_cap
                if (step_idx > 0 or abs(cur_f) > self.recentre_max_offset_mm or step_cls == FrontClass.AMBIGUOUS)
                else 0
            )
            self.get_logger().info(
                f"[SCAN] fore-aft re-centre {attempts_used}/{self.recentre_max_attempts}: front {cur_front:.0f} mm -> "
                f"offset {cur_f:+.0f} mm (step_cap={step_param or self.recentre_max_offset_mm:.0f} mm), "
                f"sigma_fa={self._fa.sigma_mm:.0f} mm")
            t_step_start = time.monotonic()
            ok, reason, _ticks = self._execute_primitive_detail(Primitive.RECENTRE, step_param, scan_motion=True)[:3]
            if ok:
                self._fa.on_front_anchor()
            else:
                self.get_logger().warn(f"[SCAN] re-centre did not complete ({reason})")
                break
            time.sleep(self.front_settle_s)
            self._wait_fresh_front_sample(0.6)
            post_front = self._fresh_post_recentre_front_mm(max(self._last_done_t, t_step_start))
            if post_front is None or not math.isfinite(post_front) or classify_front_reading(post_front, self.band_params) == FrontClass.DEAD:
                break
            post_f = fold_offset_mm(post_front, self.band_params)
            self.get_logger().info(f"[SCAN] post-recentre front {post_front:.0f} mm -> residual offset {post_f:+.0f} mm")
            if abs(post_f) <= 40.0:
                nav.pose_provisional = False
                if getattr(nav, "scan", None) is not None:
                    nav.scan.pose_provisional = False
                clean_fa_post = True
                break
            if not (abs(post_f) < abs(cur_f) - 10.0):
                break
            cur_front = post_front
            cur_f = post_f

        if ok:
            left = self._recent_side_mm("L")
            right = self._recent_side_mm("R")
            gap = (self.cell_inner - float(getattr(self, "chassis_width", 0.15))) * 500.0
            side_check = centred_side_ranges(
                left, right, gap,
                _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_left())),
                _side_belief(nav.map.get_wall_state(pose.r, pose.c, pose.heading.turn_right())),
            )
            lateral_ok = not self._fa.lateral_untrusted
            fa_ok = self._fa_allows_certain()
            if side_check is True:
                self._fa.on_side_echo(True)
                nav.pose_certain = fa_ok and not nav.pose_provisional
                if not fa_ok and not nav.pose_provisional:
                    self._withhold_certain(nav, "side ranges centred")
            elif side_check is False:
                nav.pose_certain = False
            else:
                if clean_fa_post and not nav.pose_provisional and not was_clamped:
                    nav.pose_certain = lateral_ok and fa_ok
                    if lateral_ok and not fa_ok:
                        self._withhold_certain(nav, "front re-centred with inconclusive sides")
                else:
                    nav.pose_certain = nav.pose_certain and lateral_ok and fa_ok
            nav.sigma_fa = self._fa.sigma_mm
            nav.sigma_lat = self._fa.sigma_lat_mm
        attempt_label = f"{first_attempt + 1}" if attempts_used == first_attempt + 1 else f"{first_attempt + 1}-{attempts_used}"
        self._why("FORE_AFT_RECENTER", "DONE" if ok else "NOT_COMPLETED",
                  f"{lead}{echo}: fore-aft re-centre {attempt_label}/{self.recentre_max_attempts} "
                  f"{'completed' if ok else 'did not complete (' + reason + ')'}; "
                  f"pose {'certain' if nav.pose_certain else 'uncertain'}", nav, decided_by="rule:fore_aft_recentre",
                  acoustic=AcousticEvidence(front_mm=front_mm, front_state="echo"))
        return ok

    def _note_scan_k0_stall(self, nav, start: Pose, pre_mm: float, post_mm: float) -> None:
        """Bound repeated k=0 FWD stalls on one SCAN edge (batch-6 A1: 100 identical FWDs until the deadline).

        Counted only where the map did not already become a WALL (the edge is believed OPEN or the echo is far). At
        ``scan_k0_stall_limit`` the edge is blocked in the explorer: never a frontier, never planned through, never a
        written WALL. The scan then ends INCOMPLETE with the real reason unless other frontiers remain.
        """
        key = (start.r, start.c, int(start.heading))
        self._scan_k0_stalls[key] = self._scan_k0_stalls.get(key, 0) + 1
        count = self._scan_k0_stalls[key]
        limit = int(self.get_parameter("scan_k0_stall_limit").value)
        self.get_logger().warn(
            f"[SCAN] FWD stall {count}/{limit} on edge ({start.r},{start.c}) {start.heading.label} "
            f"(front pre={pre_mm:.0f} mm post={post_mm:.0f} mm)")
        if count >= limit:
            nav.scan.block_edge(
                start.r, start.c, start.heading,
                f"FWD stalled {count}x at ({start.r},{start.c}) {start.heading.label} (front {pre_mm:.0f}->{post_mm:.0f} mm)")
            self.get_logger().warn(f"[SCAN] edge ({start.r},{start.c}) {start.heading.label} blocked: {nav.scan.reason}")
            self._why("EDGE_BLOCKED", "FWD_STALLED",
                      f"edge ({start.r},{start.c}) {start.heading.label} stalled {count} FWDs in a row (front "
                      f"{pre_mm:.0f} -> {post_mm:.0f} mm): blocked, never planned through and never a frontier; "
                      f"not a written wall", nav, pose=start, decided_by="rule:k0_stall_limit",
                      acoustic=AcousticEvidence(front_mm=post_mm))

    def _mark_travel_unanchored(self, nav, why: str) -> None:
        """R30b (seed 578879): a FWD whose travel verdict is MISMATCH with the correction withheld
        (anchor UNKNOWN) leaves the pose unanchored - the ruler disagreed with the commanded move but
        no map band corroborated either hypothesis. The old path only counted ``travel_unverified``
        and kept ``pose_certain=True``, so the next looks (flank 164/166 mm corner graze at ~112 mm
        lateral offset) promoted a wrong WALL. Reuses the provisional mechanism (no new flag):
        looks stay uncertain until ``mark_anchor()`` clears it in one place - a head-on front/back
        range re-anchor or an accepted Markov confirmation."""
        nav.pose_provisional = True
        nav.pose_certain = False
        if getattr(nav, "scan", None) is not None:
            nav.scan.pose_provisional = True
        self.get_logger().warn(f"[TRAVEL] {why}; pose provisional until re-anchored (looks uncertain)")
        self._why("TRAVEL_CORRECTION", "WITHHELD",
                  f"{why}: the front ruler disagrees with the commanded move and no known wall corroborates either "
                  f"cell; the belief stays the best estimate, pose provisional until re-anchored", nav,
                  decided_by="rule:travel_ruler")

    FWD_DEFLECTION_DEG = 15.0     # a straight 1-cell FWD yaws a few degrees; past this the move was knocked off its line

    def _fwd_deflection_deg(self, before_yaw) -> Optional[float]:
        """|IMU yaw change| over the move that just ended, in degrees; None when either reading is missing."""
        if before_yaw is None or self._latest_yaw is None:
            return None
        b_val = before_yaw[1] if isinstance(before_yaw, (tuple, list)) else before_yaw
        a_val = self._latest_yaw[1] if isinstance(self._latest_yaw, (tuple, list)) else self._latest_yaw
        try:
            return math.degrees(abs(math.remainder(float(a_val) - float(b_val), 2 * math.pi)))
        except (TypeError, ValueError):
            return None

    def _verify_after_fwd(self, nav, pre: List[Optional[float]], cells: int,
                          pre_side: Optional[Tuple[Optional[float], Optional[float]]] = None,
                          before_yaw: Optional[Tuple[float, float]] = None) -> bool:
        """After a successful FWD DONE: (1) front-range travel vs commanded cells (correct the belief when the
        ruler says the robot is elsewhere), (2) front range vs the map. True = go on planning; False = FAULT."""
        if not (self.front_check_enabled or self.travel_check_enabled):
            return True
        post = self._post_fwd_samples()
        # R34 (replay 1795426103 seed 891285): a FWD that yawed 18 deg and stopped 71 mm after the start read
        # 'CONSISTENT, travelled 362 mm' because the front echo had switched to the neighbouring (oblique) wall.
        # A ruler read off a different obstacle after a deflection proves nothing about travel: whatever the verdict,
        # a deflected scan move leaves the cell belief provisional and records no traversal.
        deflected_deg = self._fwd_deflection_deg(before_yaw)
        deflected = (nav.mode == NavMode.SCAN and deflected_deg is not None
                     and deflected_deg > self.FWD_DEFLECTION_DEG)
        if deflected:
            nav.pose_provisional = True
            nav.pose_certain = False
            if getattr(nav, "scan", None) is not None:
                nav.scan.pose_provisional = True
            self.get_logger().warn(
                f"[TRAVEL] deflected FWD (yaw Δ={deflected_deg:.1f}° > {self.FWD_DEFLECTION_DEG:.0f}°): the front echo may come "
                f"from a different wall; pose provisional, no traversal recorded")
            self._why("TRAVEL_UNVERIFIED", "DEFLECTED",
                      f"the robot yawed {deflected_deg:.1f} deg over the move, so a front ruler reading is not proof of "
                      f"travel: pose provisional", nav, decided_by="rule:travel_ruler")
        if self.travel_check_enabled and len(pre) >= self.front_params.samples and len(post) >= self.front_params.samples:
            self.get_logger().info(f"TRAVEL DEBUG: pre={pre} post={post}")
            verdict, k, detail = check_travel(pre, post, cells, self.travel_params)
            self.get_logger().info(f"TRAVEL VERDICT: {verdict} k={k} detail={detail}")
            if verdict == TravelVerdict.CONSISTENT:
                pre_mm = _stable_median(pre, self.travel_params)
                post_mm = _stable_median(post, self.travel_params)
                if (self.fa_kalman_enabled and not deflected and pre_mm is not None and post_mm is not None
                        and pre_mm <= self.far_echo_reliable_window_mm
                        and post_mm <= self.far_echo_reliable_window_mm):
                    fused = fuse_fore_aft_travel(
                        pre_mm, post_mm, cells * self.travel_params.pitch_mm,
                        motion_sigma_mm=self.fa_kalman_motion_sigma_mm,
                        range_sigma_mm=self.fa_kalman_range_sigma_mm,
                        gate_nis=self.fa_kalman_gate_nis,
                    )
                    if fused.accepted:
                        sigma = self._fa.correct_last_fwd(fused.error_mm, fused.sigma_mm)
                        nav.sigma_fa = sigma
                        self.get_logger().info(
                            f"[POSE] fore-aft KF travel={fused.travel_mm:.0f}+-{fused.sigma_mm:.0f} mm "
                            f"(command {fused.commanded_mm:.0f}, sigma_fa={sigma:.0f} mm)")
                if (nav.mode == NavMode.SCAN and getattr(nav, "scan", None) is not None and cells == 1
                        and not deflected):
                    start = nav.pose.forward(-cells)
                    # ZC-MARKOV: under a recovering pose this is kept provisional (passable, never written OPEN)
                    nav.record_verified_traversal(start.r, start.c, start.heading)
                    self._scan_k0_stalls.pop((start.r, start.c, int(start.heading)), None)
                    self._scan_far_k0_run = 0
            elif verdict == TravelVerdict.NO_DATA:
                side_verified = False
                if self.side_post_check_enabled and cells == 1 and pre_side is not None:
                    self._wait_fresh_side_sample(0.4)
                    post_l = self._recent_side_mm("L", since=self._last_done_t)
                    post_r = self._recent_side_mm("R", since=self._last_done_t)
                    pre_l, pre_r = pre_side
                    start = nav.pose.forward(-cells)
                    target = nav.pose
                    with self._lock:
                        side_verified, side_name, pre_val, post_val = nav.verify_side_post_travel(
                            pre_l, post_l, pre_r, post_r,
                            start_pose=start, target_pose=target,
                            params=self.side_post_params,
                        )
                    if side_verified:
                        pre_str = f"{pre_val:.0f}" if pre_val is not None else "None"
                        post_str = f"{post_val:.0f}" if post_val is not None else "None"
                        self.get_logger().info(f"[TRAVEL] side-post verified {side_name} pre={pre_str} post={post_str}")
                        self._why("TRAVEL_UNVERIFIED", "SIDE_POST_VERIFIED",
                                  f"front ruler silent ({detail}): travel verified by the {side_name} side-sonar post "
                                  f"({pre_str} -> {post_str} mm)", nav, decided_by="rule:side_post")

                if not side_verified:
                    self.travel_unverified += 1        # no usable ruler (no echo / unstable): counted, never guessed
                    nav.unverified_fwd += 1
                    yaw_delta_deg = 0.0
                    if before_yaw is not None and self._latest_yaw is not None:
                        b_val = before_yaw[1] if isinstance(before_yaw, (tuple, list)) else before_yaw
                        a_val = self._latest_yaw[1] if isinstance(self._latest_yaw, (tuple, list)) else self._latest_yaw
                        yaw_delta_deg = math.degrees(abs(math.remainder(a_val - b_val, 2 * math.pi)))
                    is_deflected = yaw_delta_deg > 15.0
                    is_lost_echo = any(v is not None and v > 500.0 for v in pre) and all(v is None for v in post)
                    if is_deflected or is_lost_echo:
                        nav.pose_provisional = True
                        nav.pose_certain = False
                        self.get_logger().warn(
                            f"[TRAVEL] deflected/lost-echo FWD (yaw Δ={yaw_delta_deg:.1f}°): pose provisional"
                        )
                        self._why("TRAVEL_UNVERIFIED", "DEFLECTED_OR_LOST_ECHO",
                                  f"front ruler silent ({detail}) and the robot "
                                  + (f"yawed {yaw_delta_deg:.1f} deg over the move" if is_deflected else "lost its front echo")
                                  + ": pose provisional", nav, decided_by="rule:travel_ruler")
                    else:
                        # Counted, not provisional (decision of 2026-11-23, evidence in REPORT-SMART-CORE-V2-INTEGRATE
                        # Task 8): the firmware reports DONE only when it saw a valid front echo during the move, so a
                        # silent at-rest ruler is no contrary evidence; a bare NO_DATA never made a map wrong in the logs.
                        self._why("TRAVEL_UNVERIFIED", "COUNTED",
                                  f"front ruler silent ({detail}): the move counts as the firmware reported it, pose "
                                  f"kept (not provisional: nothing contradicts the move)", nav, decided_by="rule:travel_ruler")
            elif verdict == TravelVerdict.MISMATCH and k < 0:
                self.travel_unverified += 1        # target opened up or changed: cannot measure travel against different obstacle
                nav.unverified_fwd += 1
                self.get_logger().info(f"front-range ruler: target opened up or changed ({detail}); travel unverified")
                if nav.mode == NavMode.SCAN:
                    self._mark_travel_unanchored(nav, f"travel MISMATCH (range grew, {detail})")
                else:
                    self._why("TRAVEL_UNVERIFIED", "TARGET_CHANGED",
                              f"the echo ahead opened up or changed during the move ({detail}): travel unverified, counted", nav,
                              decided_by="rule:travel_ruler")
            elif verdict == TravelVerdict.MISMATCH:
                pre_mm = _stable_median(pre, self.travel_params)
                post_mm = _stable_median(post, self.travel_params)
                with self._lock:
                    anchor = (nav.anchor_travel_mismatch(cells, k, pre_mm, post_mm,
                                                         self.travel_params.pitch_mm)
                              if pre_mm is not None and post_mm is not None else TravelAnchor.UNKNOWN)
                if anchor != TravelAnchor.CORRECT:
                    # Check for trusted k=0 before withholding correction:
                    # Strict k=0 gate bounded by pitch + 150 mm (515 mm). Far echoes (> 1 m) down
                    # open corridors are unanchored travel, never physical wall collisions.
                    # R18 Fix 3: k=0 physical wall stop revert requires post reading <= 120 mm OR a confirmed end wall in the map.
                    # Corridor grazes at 400+ mm never revert travel (open edge stalls must have post < 400 mm).
                    start = nav.pose.forward(-cells)
                    # After an ESCAPE exit crossing the start cell can lie outside the grid: no map edge there.
                    if nav.map.is_inside(start.r, start.c):
                        st, conf = nav.map.get_wall(start.r, start.c, start.heading)
                    else:
                        st, conf = WallState.UNKNOWN, 0.0
                    confirmed_wall = (st == WallState.WALL and conf >= 0.8)
                    if st == WallState.OPEN:
                        is_physical_wall_stop = (
                            k == 0
                            and pre_mm is not None
                            and post_mm is not None
                            and post_mm < 400.0
                        )
                    else:
                        is_physical_wall_stop = (
                            k == 0
                            and pre_mm is not None
                            and post_mm is not None
                            and post_mm <= self.travel_params.pitch_mm + 150.0
                            and (post_mm <= 120.0 or confirmed_wall)
                        )
                    # In A->B navigation on a known map, an obstacle or stall on a known OPEN edge
                    # is an unexpected obstacle that must be caught and faulted by front_check.
                    if is_physical_wall_stop and not (nav.mode == NavMode.A_TO_B and st == WallState.OPEN and conf >= 0.8):
                        if nav.mode == NavMode.A_TO_B and (nav.pose.r, nav.pose.c) in nav.goal_cells:
                            return self._fault_position(
                                nav, "position uncertain: arrival travel mismatch unanchored", detail
                            )
                        self.get_logger().warn(
                            f"trusted k=0 FWD mismatch ({detail}): "
                            f"reverting pose to ({start.r},{start.c}) facing {start.heading.label}"
                        )
                        nav.apply_travel_correction(cells, 0)
                        self._belief_pose = nav.pose
                        self.travel_corrections += 1
                        if st != WallState.OPEN:
                            nav.map.set_wall(start.r, start.c, start.heading, WallState.WALL, confidence=1.0)
                            if getattr(nav, "scan", None) is not None:
                                nav.scan.record_wall(start.r, start.c, start.heading)
                        elif nav.mode == NavMode.SCAN and getattr(nav, "scan", None) is not None:
                            self._note_scan_k0_stall(nav, start, pre_mm, post_mm)
                        self._why("TRAVEL_REVERT", "DID_NOT_ADVANCE",
                                  f"trusted k=0 FWD mismatch ({detail}): the robot did not leave ({start.r},{start.c}); "
                                  f"belief reverted there"
                                  + ("; the edge is now a WALL on the map" if st != WallState.OPEN else ""), nav,
                                  pose=start, decided_by="rule:travel_ruler",
                                  acoustic=AcousticEvidence(front_mm=post_mm))
                        self._execute_primitive_action(Primitive.HALT, 0)
                        return True

                    pitch = self.travel_params.pitch_mm
                    travelled_mm = pre_mm - post_mm
                    reliable_limit = self.far_echo_reliable_window_mm

                    if nav.mode == NavMode.SCAN and k == 0 and cells == 1:
                        if (
                            self.far_echo_k0_two_hypothesis
                            and post_mm <= reliable_limit
                            and post_mm > 120.0
                            and travelled_mm < 0.5 * pitch
                        ):
                            # Review R27b rule: MISMATCH k=0 with travel < 0.5 pitch and an in-window post echo > 120 mm:
                            # do NOT revert and do NOT hold. Keep the advanced pose, but set it provisional
                            # AND record a two-hypothesis marker {start cell, advanced cell} (same heading).
                            self.travel_unverified += 1
                            nav.unverified_fwd += 1
                            self._scan_far_k0_run += 1
                            nav.pose_provisional = True
                            nav.pose_certain = False
                            start_cell = (start.r, start.c)
                            adv_cell = (nav.pose.r, nav.pose.c)
                            nav.two_hypothesis_marker = {start_cell, adv_cell}
                            if getattr(nav, "scan", None) is not None:
                                nav.scan.two_hypothesis_marker = {start_cell, adv_cell}
                            self.get_logger().warn(
                                f"[TRAVEL] far-echo k=0 ({detail}): post {post_mm:.0f} mm in window (>120mm), "
                                f"pose kept at advanced ({nav.pose.r},{nav.pose.c}) facing {nav.pose.heading.label} "
                                f"with two-hypothesis marker {{{start_cell}, {adv_cell}}} "
                                f"(sigma_fa={self._fa.on_fwd(anchored=False):.0f} mm grows)")
                            self._why("TRAVEL_UNVERIFIED", "TWO_HYPOTHESES",
                                      f"far echo {post_mm:.0f} mm and under half a cell of travel ({detail}): the robot is "
                                      f"in one of two cells, {start_cell} or {adv_cell}; belief kept at {adv_cell}, "
                                      f"pose provisional", nav, pose=start, decided_by="rule:travel_ruler",
                                      acoustic=AcousticEvidence(front_mm=post_mm))
                        elif pre_mm > reliable_limit and post_mm > reliable_limit:
                            # Truly unverifiable: both pre and post beyond reliable window (> 760 mm).
                            # Restore R26 behavior: accept move (pose stands at advanced), NO pose_provisional,
                            # keep only unverified_fwd count (re-anchor at next near wall).
                            self.travel_unverified += 1
                            nav.unverified_fwd += 1
                            self._scan_far_k0_run += 1
                            self.get_logger().warn(
                                f"[SCAN] far-echo k=0 FWD {self._scan_far_k0_run}: travel unverified beyond the "
                                f"{reliable_limit:.0f} mm reliable window, accepted "
                                f"(sigma_fa={self._fa.on_fwd(anchored=False):.0f} mm grows; re-anchor at the next near wall) "
                                f"({detail})")
                            self._why("TRAVEL_UNVERIFIED", "ACCEPTED_FAR_ECHO",
                                      f"both front readings beyond the {reliable_limit:.0f} mm reliable window ({detail}): "
                                      f"travel counted, not provisional; re-anchor at the next near wall", nav,
                                      decided_by="rule:travel_ruler")
                        else:
                            self.travel_unverified += 1
                            nav.unverified_fwd += 1
                            self.get_logger().info(f"front-range correction withheld ({anchor}): {detail}")
                            self._mark_travel_unanchored(nav, f"front-range correction withheld ({anchor}): {detail}")
                    else:
                        self.travel_unverified += 1
                        nav.unverified_fwd += 1
                        self.get_logger().info(f"front-range correction withheld ({anchor}): {detail}")
                        if nav.mode == NavMode.SCAN:
                            self._mark_travel_unanchored(nav, f"front-range correction withheld ({anchor}): {detail}")
                    if nav.mode == NavMode.A_TO_B and (nav.pose.r, nav.pose.c) in nav.goal_cells:
                        # Goal arrival cannot be claimed on an unanchored travel mismatch (run 103721)
                        if post_mm is not None and (post_mm <= 150.0 or k >= 2):
                            return self._fault_position(
                                nav, "position uncertain: arrival travel mismatch unanchored", detail)
                else:
                    self.get_logger().warn(
                        f"anchored front-range mismatch after FWD x{cells} ({detail}); re-measuring after STOP")
                    self._execute_primitive_action(Primitive.HALT, 0)
                    post = self._post_fwd_samples()
                    verdict, k2, detail2 = check_travel(pre, post, cells, self.travel_params)
                    post_mm = _stable_median(post, self.travel_params)
                    if verdict != TravelVerdict.MISMATCH or k2 != k or post_mm is None:
                        return self._fault_position(
                            nav, "position uncertain: front-range travel is ambiguous after FWD",
                            f"first: {detail}; re-measure: {verdict}, {detail2}")
                    with self._lock:
                        anchor = nav.anchor_travel_mismatch(cells, k, pre_mm, post_mm,
                                                            self.travel_params.pitch_mm)
                        fixed = (anchor == TravelAnchor.CORRECT
                                 and nav.apply_travel_correction(cells, k))
                        if fixed:
                            self._belief_pose = nav.pose
                            self.travel_corrections += 1
                    if not fixed:
                        return self._fault_position(
                            nav, "position uncertain: front-range travel disagrees with FWD", detail2)
                    self.get_logger().warn(
                        f"BELIEF CORRECTED from range ruler (correction #{self.travel_corrections}): {detail2}; "
                        f"now ({nav.pose.r},{nav.pose.c}) facing {nav.pose.heading.label}")
                    self._why("TRAVEL_CORRECTION", "CORRECTED",
                              f"BELIEF CORRECTED from the front ruler (correction #{self.travel_corrections}): the FWD "
                              f"covered {k} cell(s), not {cells} ({detail2}); known walls before and after agree", nav,
                              decided_by="rule:travel_ruler",
                              acoustic=AcousticEvidence(front_mm=post_mm))
        if self.front_check_enabled:
            bad = (FrontVerdict.INCONSISTENT, FrontVerdict.NO_SAMPLES)
            verdict, detail = self._front_verdict(nav, post)
            if verdict in bad:
                self.get_logger().warn(f"front range check failed after FWD ({detail}); re-sensing with STOP")
                self._execute_primitive_action(Primitive.HALT, 0)
                verdict, detail = self._front_verdict(nav, self._post_fwd_samples())
                if verdict in bad:
                    self.front_check_failures += 1
                    to_markov = nav.mode == NavMode.SCAN and verdict == FrontVerdict.INCONSISTENT
                    self._why("FRONT_CHECK", "PROVISIONAL" if to_markov else "FAULT",
                              f"front range contradicts the map after the FWD ({detail}), also after a STOP and a "
                              f"re-measure: " + ("pose provisional, Markov recovery decides" if to_markov
                                                 else "position uncertain, no further autonomous motion"), nav,
                              decided_by="rule:front_check")
                    if to_markov:
                        nav.pose_provisional = True
                        nav.pose_certain = False
                        self.get_logger().warn(
                            f"[MARKOV] front range inconsistent after FWD ({detail}): "
                            f"pose provisional; triggering Markov recovery"
                        )
                        return True
                    reason = ("position uncertain: no front range" if verdict == FrontVerdict.NO_SAMPLES
                              else "position uncertain: front range inconsistent after FWD")
                    return self._fault_position(nav, reason, detail)
        return True

    def _on_robot_state_topic(self, msg: String):
        self._robot_state_topic_t = time.monotonic()
        self._on_robot_state(msg)

    def _on_robot_state(self, msg: String):
        """Invalidate maze alignment on a fresh DISARMED->ARM frame after startup.

        Fault recovery transitions directly from FAULT_* to ARMED and preserves
        the firmware reference. A later DISARMED->ARM captures a new reference;
        because the brain cannot infer physical north, require a restart with a
        matching start_heading before accepting more autonomy.
        """
        state = (msg.data or "").strip().upper()
        with self._lock:
            if state and state != "HEARTBEAT":
                self._fw_state = state
            if state == "DISARMED":
                if self._ever_armed:
                    self._disarmed_after_arm = True
                    if self.navigator is not None and (self._running or self.stage == "SCAN_STOPPING"):
                        self.navigator.status = NavStatus.FAULT
                        self.navigator.fault_reason = "link lost"
                        self._finish_navigation(self.navigator)
                else:
                    self._disarmed_before_first_arm = True
                    self._heading_frame_valid = True
                    self._heading_frame_error = ""
                return
            if state != "ARMED":
                return
            if not self._ever_armed and self._disarmed_before_first_arm and self._restored_pose:
                # Brain restarted, car seen DISARMED, now armed (by the bridge): the fresh ARM made the car's present
                # facing k=0, and that facing is the saved one - not the saved arm_ref of the old frame.
                self.arm_heading_reference = self._belief_pose.heading
                self._heading_frame_valid = True
                self._heading_frame_error = ""
            elif not self._ever_armed and not self._disarmed_before_first_arm and self._restored_pose:
                # Brain restarted while the car stayed ARMED: the saved frame (arm_ref) is the firmware's frame.
                self._heading_frame_valid = True
                self._heading_frame_error = ""
            elif self.auto_resume and self._ever_armed and self._disarmed_after_arm:
                # Fresh DISARMED->ARM (car rebooted, or the owner's Start re-armed it): the firmware takes the car's
                # CURRENT facing as k=0, and the car has not moved since the last saved position, so that facing is
                # the belief heading. The frame stays valid; nothing has to be re-entered.
                self.arm_heading_reference = self._belief_pose.heading
                self._heading_frame_valid = True
                self._heading_frame_error = ""
                self.get_logger().info(
                    f"[STATE] re-armed: heading frame re-anchored to the saved facing {self._belief_pose.heading.label}")
            elif not self._ever_armed and not self._disarmed_before_first_arm:
                self._heading_frame_valid = False
                self._heading_frame_error = (
                    "the car's facing is unknown: place the car again (tap its square in Place the car)"
                )
                self.stage = "FAULT"
                self.fault_reason = self._heading_frame_error
            elif self._ever_armed and self._disarmed_after_arm:
                self._heading_frame_valid = False
                self._heading_frame_error = (
                    "the car restarted: place the car again (tap its square in Place the car)"
                )
                if self.navigator is not None and self._running:
                    self.navigator.status = NavStatus.FAULT
                    self.navigator.fault_reason = self._heading_frame_error
                    self._finish_navigation(self.navigator)
                else:
                    self.stage = "FAULT"
                    self.fault_reason = self._heading_frame_error
            self._ever_armed = True
            self._disarmed_after_arm = False

    @property
    def geometry(self) -> MazeGeometry:
        return MazeGeometry(rows=int(self.height), cols=int(self.width), inner_mm=round(self.cell_inner * 1000.0, 1),
                            wall_mm=round((self.cell_pitch - self.cell_inner) * 1000.0, 1))

    def _apply_geometry_params(self) -> None:
        """Every distance rule from the owner's maze geometry (core/geometry.py). The ROS parameters hold the values
        tuned on the reference maze (350 mm inside, 365 mm pitch); near() shifts a reading of this cell's own wall by
        the change of the chassis-to-wall gap, span() scales a multi-cell distance by the pitch."""
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        g = self.geometry
        self.front_params = FrontCheckParams(
            front_stop_mm=g.near(float(gp("front_check_front_stop_mm"))), wall_tol_mm=float(gp("front_check_wall_tol_mm")),
            open_min_mm=g.span(float(gp("front_check_open_min_mm"))), samples=max(1, int(gp("front_check_samples"))))
        self.far_echo_reliable_window_mm = g.span(float(gp("far_echo_reliable_window_mm")))
        self.travel_params = TravelCheckParams(
            pitch_mm=self.cell_pitch * 1000.0, margin_mm=float(gp("travel_check_margin_mm")),
            max_spread_mm=float(gp("travel_check_max_spread_mm")), max_range_mm=float(gp("travel_check_max_range_mm")))
        self.band_params = FrontBandParams(
            nominal_mm=g.near(float(gp("front_band_nominal_mm"))), pitch_mm=self.cell_pitch * 1000.0,
            tolerance_mm=float(gp("front_band_tolerance_mm")))
        self.recentre_max_front_mm = g.span(float(gp("recentre_max_front_mm")))
        self.side_post_params = SidePostParams(
            near_max_mm=g.near(float(gp("side_post_near_max_mm"))),
            far_min_mm=g.span(float(gp("side_post_far_min_mm"))),
            min_confidence=float(gp("side_post_min_confidence")),
        )
        self.side_graze_max_mm = g.near(float(gp("side_graze_max_mm")))
        self.exit_echo_near_mm = g.span(float(gp("exit_echo_near_mm")))
        ref = HeadingCheckParams()
        self.heading_params = HeadingCheckParams(
            near_mm=g.span(ref.near_mm), wall_mm=g.near(ref.wall_mm), open_mm=g.near(ref.open_mm),
            match_tol_mm=ref.match_tol_mm, match_tol_frac=ref.match_tol_frac, map_min_conf=ref.map_min_conf,
            min_support=ref.min_support, min_contradictions=ref.min_contradictions)

    def _start_navigation(self, mode: str, goals) -> str:
        """Caller holds the lock. Single planner path: every mode runs a Navigator."""
        if self._agent_motion_lock.locked():
            # An agent primitive is in flight: the belief is mid-move and the motors are taken.
            raise ValueError("an agent motion is still executing; wait for it to finish before starting autonomy")
        if self.stage in ("SCANNING", "SCAN_STOPPING"):
            if self.stage == "SCANNING" and mode == "SCAN":
                return "Scan already running"
            raise ValueError("Stop scanning and wait for the robot to settle before changing modes")
        if mode == "SCAN" and self._fw_state != "ARMED":
            raise ValueError("ARM the robot before starting Scan")
        if self._pitch_error:
            # R6: every distance rule (travel ruler, pose-ambiguous band, fold offsets) reads the
            # pitch; an unestablished pitch would put them all 4.1% off (350 vs 365 mm). Refuse, don't guess.
            raise ValueError(f"cannot start autonomous navigation, the cell pitch is unknown: {self._pitch_error}")
        if not self._heading_frame_valid:
            raise ValueError(self._heading_frame_error)
        if self._heading_uncertain:
            # An agent turn did not complete: the facing is unknown until the owner places the robot. The re-anchor
            # below only tests sonar signatures against the STALE heading, so it must not get the chance.
            raise ValueError(AGENT_HEADING_UNCERTAIN_START)
        pose = self._belief_pose
        pose_trust = "the pose was trusted as it was"
        if self._scan_pose_needs_realign and mode == "SCAN":
            pose = self._relocalise_scan_pose()
            self._belief_pose = pose
            self._scan_pose_needs_realign = False
            self._manual_pose_rebase(pose)
            pose_trust = "the pose was re-localised by the 3-sensor profile after the pause"
        elif not self._manual_pose_valid:
            if self._scan_pose_needs_realign:
                raise ValueError("Scan position uncertain. Place the car again before continuing")
            pose = self._reanchor_pose()   # dead-reckon + sonar signature, or raise
            self._belief_pose = pose       # the re-anchored cell is the belief from now on
            pose_trust = "the pose was re-anchored by dead-reckon and the sonar signature"
        if not self.maze_map.is_inside(pose.r, pose.c):
            if self.stage == "ESCAPED" and mode != "SCAN":
                pose = self.start_pose  # previous run ended outside because it escaped: robot was re-placed
                self._manual_pose_rebase(pose, keep_invalid=True)  # unverified re-placement
                pose_trust = "the start cell after an escape: the robot was re-placed, unverified"
            else:
                raise ValueError("robot pose is outside the maze; place the car again (tap its square in Place the car)")
        nav_kwargs = dict(
            use_absolute_heading=self.use_absolute_heading,
            exit_echo_near_mm=self.exit_echo_near_mm,
            unverified_fwd_limit=int(self.get_parameter("unverified_fwd_limit").value),
            scan_turn_retry_limit=int(self.get_parameter("scan_turn_retry_limit").value),
            far_echo_k0_two_hypothesis=self.far_echo_k0_two_hypothesis,
            total_look_bound=self.total_look_bound,
            completion_seal_gate=self.completion_seal_gate,
            no_direct_open_to_wall=self.no_direct_open_to_wall,
            reanchor_lateral_verify=self.reanchor_lateral_verify,
            post_turn_close_front=self.post_turn_close_front,
            fa_certain_max_sigma_mm=self.fa_certain_max_sigma_mm,
            cell_pitch_mm=self.travel_params.pitch_mm,
            gap_shift_mm=self.geometry.gap_shift_mm,
        )
        if mode == "ESCAPE":
            self.scan = None
            self._scan_path = None
            self._scan_reason = ""
            self.maze_map = MazeMap(self.height, self.width, known_border=False)
            nav = Navigator(self.maze_map, NavMode.ESCAPE, pose, **nav_kwargs)
            goal = None
        elif mode == "SCAN":
            if self._running:
                raise ValueError("Stop the current autonomous mode before starting Scan")
            # SCAN_PAUSED is an explicit resume and retains its accumulated map. A run that ended
            # SCAN_INCOMPLETE may contain disputed/provisional evidence, so pressing Scan again starts
            # a clean survey without requiring a process restart.
            if (self.scan is None or self.stage == "SCAN_INCOMPLETE"
                    or (self.stage == "SCAN_COMPLETE" and getattr(self.scan, "partial_complete", False))):
                self.maze_map = MazeMap(self.height, self.width, known_border=False)
                self.scan = ScanExplorer(
                    self.maze_map,
                    (pose.r, pose.c),
                    far_echo_k0_two_hypothesis=self.far_echo_k0_two_hypothesis,
                    total_look_bound=self.total_look_bound,
                    completion_seal_gate=self.completion_seal_gate,
                    no_direct_open_to_wall=self.no_direct_open_to_wall,
                    reanchor_lateral_verify=self.reanchor_lateral_verify,
                    post_turn_close_front=self.post_turn_close_front,
                    fa_certain_max_sigma_mm=self.fa_certain_max_sigma_mm,
                    lateral_untrusted_sigma_mm=self._fa.lateral_untrusted_sigma_mm,
                )
            self.scan.reset_retries()
            self._scan_k0_stalls.clear()
            self._scan_far_k0_run = 0
            self._recentre_attempts.clear()
            self._scan_recentre_cell = None
            self._scan_recentre_tries.clear()
            self._reported_unresolved = ""
            self._graze_noted.clear()
            self._fa.reset()
            self._scan_reason = ""
            self._latest_obs = None
            nav = Navigator(self.maze_map, NavMode.SCAN, pose, scan=self.scan, **nav_kwargs)
            goal = None
        else:
            if mode == "MICROMOUSE":
                self.scan = None
                self._scan_path = None
                self._scan_reason = ""
            known_only = False
            if mode == "A_TO_B" and self.scan is not None:
                # Go-to-cell after a scan: stay on confirmed openings when they reach the goal. When they do not
                # and the scan is INCOMPLETE, the goal may lie behind unscanned edges: explore towards it with
                # unknown edges treated as open (classic micromouse flood-fill, re-planned at every new wall)
                # instead of refusing. Only a COMPLETE scan with no path is a real "unreachable"
                # (owner report 2026-12-08: every go-to-cell after a partial scan was refused).
                self._scan_path = find_shortest_path(
                    self.maze_map, (pose.r, pose.c), set(goals), treat_unknown_as_open=False)
                if self._scan_path is not None:
                    known_only = True
                elif self.scan.complete and not getattr(self.scan, "partial_complete", False):
                    raise ValueError("Target unreachable through the confirmed scan openings")
                else:
                    self.get_logger().info(
                        f"A_TO_B goal {sorted(goals)}: no confirmed path yet (scan incomplete); "
                        "exploring towards it through unscanned edges")
            nav = Navigator(self.maze_map, NavMode.A_TO_B, pose, goal_cells=goals,
                            known_only=known_only, **nav_kwargs)
            goal = next(iter(goals)) if mode == "A_TO_B" else None
        self.navigator = nav
        self.nav_mode = mode
        self.nav_goal = goal
        self.fault_reason = ""
        self._cancel_in_flight = False   # a stale stop flag must never cancel the new mode's first move
        self._reobserve_timeouts = 0
        self._manual_pose_rebase(pose)     # navigation owns motion from here
        self.explorer = Explorer(self.maze_map, self.goal_config, start_pose=pose)
        self.stage = {"ESCAPE": "ESCAPING", "A_TO_B": "NAVIGATING", "SCAN": "SCANNING"}.get(mode, "EXPLORING")
        where = f"at cell ({pose.r},{pose.c}) facing {pose.heading.label}"
        if mode == "SCAN" and self.scan.complete:
            nav.status = NavStatus.SCAN_COMPLETE
            self.stage = "SCAN_COMPLETE"
            self._note_locked("ALREADY_COMPLETE", "AUTONOMY", f"Scan is already complete; nothing to start {where}",
                              pose, mode=mode, decided_by="rule:scan_explorer.completion_gate",
                              pose_certain=True, maze_map=self.maze_map)
            return "Scan already complete"
        self._running = True
        self._last_start = (mode, [list(g) if isinstance(g, (tuple, list)) else g for g in (goals or [])])
        self._note_locked("STARTED", "AUTONOMY", f"{mode} started {where}; {pose_trust}", pose, mode=mode,
                          decided_by="rule:autonomy_start", pose_certain=True, maze_map=self.maze_map)
        return f"{mode} started at cell ({pose.r},{pose.c}) heading {pose.heading.label}"

    def _relocalise_scan_pose(self) -> Pose:
        """Deterministic post-pause cardinal re-localisation by 3-sensor profile matching within +-1 cell."""
        ref = self._belief_pose
        pitch_mm = self.cell_pitch * 1000.0

        # Snap candidate headings to nearest cardinal
        headings: List[Direction] = [ref.heading]
        after_yaw = self._latest_yaw
        if after_yaw is not None:
            yaw = after_yaw[1]
            cardinal = Direction(int(round((math.pi / 2 - yaw) / (math.pi / 2))) % 4)
            if cardinal not in headings:
                headings.append(cardinal)
            if self.arm_heading_reference is not None:
                k = int(round(yaw / (math.pi / 2))) % 4
                arm_cardinal = Direction((int(self.arm_heading_reference) - k) % 4)
                if arm_cardinal not in headings:
                    headings.append(arm_cardinal)

        evidence = {
            "F": self._recent_front_mm(),
            "L": self._recent_side_mm("L"),
            "R": self._recent_side_mm("R"),
        }
        wall_seen = {k: (v is not None and v < 0.82 * pitch_mm) for k, v in evidence.items()}
        open_seen = {k: (v is not None and v >= 0.82 * pitch_mm) for k, v in evidence.items()}

        # 1. Check reference cell at reference heading
        ref_sides = {rel: self.maze_map.get_wall_state(ref.r, ref.c, ref.heading.relative_to_absolute(rel))
                     for rel in ("L", "F", "R")}
        ref_contradiction = False
        ref_matches = 0
        for rel, st in ref_sides.items():
            if st == WallState.WALL and open_seen[rel]:
                ref_contradiction = True
                break
            if st == WallState.OPEN and wall_seen[rel]:
                ref_contradiction = True
                break
            if (st == WallState.WALL and wall_seen[rel]) or (st == WallState.OPEN and open_seen[rel]):
                ref_matches += 1
        if not ref_contradiction and ref_matches >= 1:
            p = Pose(ref.r, ref.c, ref.heading)
            self.get_logger().info(
                f"post-pause cardinal re-localisation: confirmed at ({p.r},{p.c}) facing {p.heading.label} ({ref_matches} sides matched)"
            )
            return p

        survivors: List[Tuple[Pose, int]] = []
        for h in headings:
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    r, c = ref.r + dr, ref.c + dc
                    if not self.maze_map.is_inside(r, c):
                        continue
                    sides = {rel: self.maze_map.get_wall_state(r, c, h.relative_to_absolute(rel))
                             for rel in ("L", "F", "R")}
                    matches = 0
                    contradiction = False
                    for rel, st in sides.items():
                        if st == WallState.WALL and open_seen[rel]:
                            contradiction = True
                            break
                        if st == WallState.OPEN and wall_seen[rel]:
                            contradiction = True
                            break
                        if (st == WallState.WALL and wall_seen[rel]) or (st == WallState.OPEN and open_seen[rel]):
                            matches += 1
                    if not contradiction and (matches >= 1 or (dr == 0 and dc == 0)):
                        survivors.append((Pose(r=r, c=c, heading=h), matches))

        if len(survivors) == 1:
            p = survivors[0][0]
            self.get_logger().info(
                f"post-pause cardinal re-localisation: unique match at ({p.r},{p.c}) facing {p.heading.label}"
            )
            return p
        if len(survivors) > 1:
            max_m = max(s[1] for s in survivors)
            best = [s for s in survivors if s[1] == max_m]
            if len(best) == 1:
                p = best[0][0]
                self.get_logger().info(
                    f"post-pause cardinal re-localisation: best match ({max_m} sides) at ({p.r},{p.c}) facing {p.heading.label}"
                )
                return p
            ref_candidates = [s for s in best if s[0].r == ref.r and s[0].c == ref.c]
            if len(ref_candidates) == 1:
                p = ref_candidates[0][0]
                self.get_logger().info(
                    f"post-pause cardinal re-localisation: resolved to reference cell at ({p.r},{p.c}) facing {p.heading.label}"
                )
                return p
        raise ValueError(
            f"Scan position uncertain: 3-sensor profile not unique within +-1 cell ({len(survivors)} matches found)"
        )

    def _reanchor_pose(self) -> Pose:
        """Caller holds the lock, called when manual driving invalidated the belief.

        Dead-reckon (accumulated /manual/drive since the trusted reference pose) bounds the
        candidate cells; the current sonar signature (front/left/right vs the learned map,
        borders known) must then match EXACTLY ONE candidate. Wall evidence must be
        decisive (median < 0.82 pitch = 'wall seen'; a longer echo = 'open seen'); UNKNOWN
        map sides give no evidence. Anything ambiguous or contradictory refuses autonomy
        (honest: never plan from a stale cell)."""
        ref = self._manual_ref_pose
        pitch_mm = self.cell_pitch * 1000.0
        # Search radius: the dead-reckoned path length in cells (>= 1). Under-search
        # refuses (safe) when the true cell falls outside; over-search collides signatures
        # and refuses too, so the tightest honest bound wins.
        radius = max(1, int(math.ceil(self._manual_disp_mm / pitch_mm)))
        rot_steps = int(round(self._manual_rot_deg / 90.0))
        # ROS angular velocity is counterclockwise, maze heading indices clockwise.
        base_h = (int(ref.heading) - rot_steps) % 4
        rot_err = abs(self._manual_rot_deg - rot_steps * 90.0)
        if rot_err < 30.0:
            headings = [Direction(base_h)]
        else:
            headings = [Direction((base_h + d) % 4) for d in (-1, 0, 1)]
        evidence = {
            "F": self._recent_front_mm(), "L": self._recent_side_mm("L"),
            "R": self._recent_side_mm("R"),
        }
        wall_seen = {k: (v is not None and v < 0.82 * pitch_mm) for k, v in evidence.items()}
        open_seen = {k: (v is not None and v >= 0.82 * pitch_mm) for k, v in evidence.items()}
        survivors: List[Pose] = []
        for h in headings:
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    r, c = ref.r + dr, ref.c + dc
                    if not self.maze_map.is_inside(r, c):
                        continue
                    sides = {rel: self.maze_map.get_wall_state(r, c, h.relative_to_absolute(rel))
                             for rel in ("L", "F", "R")}
                    matches = 0
                    ok = True
                    for rel, st in sides.items():
                        if st == WallState.WALL and open_seen[rel]:
                            ok = False   # wall expected, open seen: contradiction
                            break
                        if st == WallState.OPEN and wall_seen[rel]:
                            ok = False   # open expected, wall seen: contradiction
                            break
                        if (st == WallState.WALL and wall_seen[rel]) or (
                                st == WallState.OPEN and open_seen[rel]):
                            matches += 1
                        # st UNKNOWN: no evidence either way
                    if ok and matches >= 2:
                        survivors.append(Pose(r=r, c=c, heading=h))
        if len(survivors) == 1:
            p = survivors[0]
            self.get_logger().info(
                f"re-anchored after manual driving: dead-reckon + sonar signature -> "
                f"({p.r},{p.c}) facing {p.heading.label} (reference was "
                f"({ref.r},{ref.c}) {ref.heading.label}, {self._manual_disp_mm:.0f} mm "
                f"{self._manual_rot_deg:.0f} deg)")
            return p
        detail = (f"dead-reckon {self._manual_disp_mm:.0f} mm/{self._manual_rot_deg:.0f} deg from "
                  f"({ref.r},{ref.c}) leaves {len(survivors)} candidate cells")
        raise ValueError(
            "position unknown after manual driving: the sonar signature does not pin one "
            "cell (" + detail + "). Place the car again: tap its square in Place the car")

    # -- /agent/motion (AI agent step b, 2026-11-23) ----------------------------------------------------
    # The owner's assistant drives cell-accurate primitives through this one service. It adds no motor path:
    # every request ends in _execute_primitive_detail, the call the Navigator uses, and a FWD gets the travel
    # bookkeeping of the navigation tick (front-range ruler -> map anchor -> correction, else provisional).
    # Discipline: validate under self._lock, run the primitives and the ruler WITHOUT the lock, fold the belief
    # under the lock. A travel the ruler could not corroborate leaves the pose untrusted (_manual_pose_valid
    # False): the next autonomy start re-anchors it by sonar signature (_reanchor_pose) or refuses. There is no
    # pose-certainty shortcut.

    def _handle_agent_motion(self, request, response):
        code, param = int(request.primitive_type), int(request.param)
        try:
            response.success, response.message, response.ticks_traveled = self._agent_motion(code, param)
        except Exception as exc:  # noqa: BLE001 - a service callback must answer, and never leave a stale pose
            self.get_logger().error(f"/agent/motion {code} x{param}: {type(exc).__name__}: {exc}")
            response.success, response.message, response.ticks_traveled = False, f"agent motion failed internally ({type(exc).__name__})", 0
        self.get_logger().info(f"[AGENT] primitive {code} x{param} -> success={response.success}: {response.message}")
        return response

    def _agent_motion(self, code: int, param: int) -> Tuple[bool, str, int]:
        if code == AGENT_HALT:
            return self._agent_halt()
        if code != AGENT_BACK_CELL and code not in AGENT_PRIMITIVES:
            return False, f"unknown primitive type {code}", 0
        # Refusal semantics (invalid shape, not ARMED, autonomy owner) must not
        # depend on the few microseconds in which the previous service callback
        # is releasing its execution mutex. Preflight first, then revalidate
        # after acquiring the mutex to close the state-change race safely.
        with self._lock:
            refusal = self._agent_refusal(code, param)
            if refusal:
                return False, refusal, 0
        if not self._agent_motion_lock.acquire(blocking=False):
            self._why_belief("AGENT_BUSY", "REFUSED", f"agent motion refused: {AGENT_BUSY_MESSAGE}")
            return False, AGENT_BUSY_MESSAGE, 0
        try:
            with self._lock:
                refusal = self._agent_refusal(code, param)
                if refusal:
                    return False, refusal, 0
                req = _AgentRequest(self._belief_pose, self.maze_map, self._manual_pose_valid,
                                    self.realign_count, self._request_id, self._heading_uncertain)
            # Same bounded wait as _execute_primitive_detail_inner: right after start-up the bridge may simply not
            # be discovered yet. Outside self._lock, like every call into the action client.
            if not self.action_client.wait_for_server(timeout_sec=2.0):
                self._why_belief(AGENT_LABELS.get(code, "AGENT_MOTION"), "REFUSED",
                                 "agent motion refused: drive link unavailable (no /execute_primitive action server)",
                                 maze_map=req.maze_map, pose=req.pose, pose_certain=req.certain)
                return False, "drive link unavailable: no /execute_primitive action server (bridge down?)", 0
            try:
                return self._agent_execute(code, param, req)
            except Exception:
                # The robot may have moved while the bookkeeping failed: trust nothing until it is re-anchored.
                self._agent_fold(req, None, True)
                raise
        finally:
            self._agent_motion_lock.release()

    def _agent_refusal(self, code: int, param: int) -> str:
        """Caller holds self._lock. '' when the request may run. Pure reads: a refusal changes nothing on the
        robot, it only leaves one record in the decision ring. The wording matters: the ui_bridge gateway
        classifies a refusal by keywords in the message."""
        refusal = self._agent_refusal_reason(code, param)
        if refusal:
            try:
                self._record_decision(
                    "REFUSED", AGENT_LABELS.get(code, "AGENT_MOTION"), f"agent motion refused: {refusal}",
                    self._belief_pose, mode=self.nav_mode, decided_by="rule:agent_motion_guard",
                    pose_certain=self._manual_pose_valid, maze_map=self.maze_map)
            except Exception as exc:  # noqa: BLE001 - a record must never change the answer
                self._why_warn("AGENT_REFUSAL", exc)
        return refusal

    def _agent_refusal_reason(self, code: int, param: int) -> str:
        """Caller holds self._lock. '' when the request may run. Pure reads, no side effect at all."""
        if code == AGENT_BACK_CELL and param != 1:
            return "move_back takes exactly 1 cell (the car has no rear sonar)"
        if code == AGENT_FWD_CELL and not 1 <= param <= AGENT_MAX_FWD_CELLS:
            return f"forward takes 1 to {AGENT_MAX_FWD_CELLS} cells"
        if code in AGENT_PRIMITIVES and code != AGENT_FWD_CELL and param != 0:
            return "a turn takes no cell count (param must be 0)"
        if self._fw_state != "ARMED":
            return f"not ARMED: robot state is {self._fw_state or 'unknown'}; ARM the motors first"
        if self._running or self.stage in AGENT_RUNNING_STAGES:
            return (f"autonomy is running (mode {self.nav_mode}, stage {self.stage}): "
                    "wait for it to finish or halt it first")
        if self.stage == "SCAN_STOPPING":
            return "scan stop in progress: wait until the robot is parked"
        if self._pitch_error:
            return f"cannot move: the cell pitch is not established ({self._pitch_error})"
        if not self._heading_frame_valid:
            return "heading frame invalid: place the car again (tap its square in Place the car)"
        pose = self._belief_pose
        if code == AGENT_FWD_CELL:
            end = pose.forward(param)
            if not self.maze_map.is_inside(pose.r, pose.c) or not self.maze_map.is_inside(end.r, end.c):
                return f"forward {param} would leave the maze from ({pose.r},{pose.c}) facing {pose.heading.label}"
        if code == AGENT_BACK_CELL:
            # The car has no rear sonar: only a trusted pose and a map edge known OPEN may be driven backwards.
            if not self._manual_pose_valid:
                return "cannot move back: the position estimate is not certain (turn 180 and go forward instead)"
            behind = pose.heading.turn_180()
            target = Pose(pose.r, pose.c, behind).forward()
            state, conf = WallState.UNKNOWN, 0.0
            if self.maze_map.is_inside(pose.r, pose.c) and self.maze_map.is_inside(target.r, target.c):
                state, conf = self.maze_map.get_wall(pose.r, pose.c, behind)
            if state != WallState.OPEN or conf < 0.8:
                return "cannot move back: the cell behind is not known open on the map (the car has no rear sonar)"
        return ""

    def _why_belief(self, action, outcome, reason, pose=None, maze_map=None, **evidence) -> None:
        """One record about a request answered without a Navigator (agent motion, owner modes): the belief
        pose and its trust are the evidence. Caller does NOT hold self._lock. Never raises."""
        try:
            with self._lock:
                self._record_decision(
                    outcome, action, reason, pose or self._belief_pose, mode=self.nav_mode,
                    pose_certain=self._manual_pose_valid, maze_map=maze_map or self.maze_map, **evidence)
        except Exception as exc:  # noqa: BLE001 - a record must never stop the handler that answered
            self._why_warn(action, exc)

    def _agent_halt(self) -> Tuple[bool, str, int]:
        """Never waits for another agent motion: the firmware's STOP preempts a running primitive at once
        (motors zero, robot stays ARMED). While a mode runs, the stop path IS taken here (R32
        BUG-3): the mode tears down to MANUAL (a scan parks through SCAN_STOPPING) and the mode's
        in-flight primitive is cancelled into a firmware STOP preempt - the motors park now, no fault,
        where this used to send nothing and let the move drive itself out."""
        with self._lock:
            armed = self._fw_state == "ARMED"
            agent_moving = self._agent_motion_lock.locked()
            autonomy_owns = (self._running or self.stage in AGENT_RUNNING_STAGES
                             or self.stage == "SCAN_STOPPING" or self._stop_pending)
        if not armed:
            return True, f"nothing to halt: robot state is {self._fw_state or 'unknown'} (motors are off)", 0
        if autonomy_owns and not agent_moving:
            with self._lock:
                ok, note = self._owner_stop_locked()
            if ok:
                return True, note, 0
            return True, f"nothing to halt: {note}", 0
        ok, reason, ticks = self._execute_primitive_detail(Primitive.HALT, 0, mode_motion=False)
        if ok:
            return True, "halted", ticks
        return False, f"halt did not complete ({reason})", ticks

    def _agent_execute(self, code: int, param: int, req: _AgentRequest) -> Tuple[bool, str, int]:
        """Caller holds _agent_motion_lock and never self._lock."""
        if code == AGENT_BACK_CELL:
            return self._agent_move_back(req)
        if code == AGENT_FWD_CELL:
            return self._agent_forward(param, req)
        return self._agent_turn(AGENT_PRIMITIVES[code], req)

    def _agent_preempted(self, req: _AgentRequest) -> bool:
        """Another dispatcher (the autonomy loop's STOP after /maze/stop, an agent HALT) sent a primitive since
        ``req.request_id`` was stamped: the owner intervened, so nothing more may move."""
        return self._request_id != req.request_id

    def _agent_dispatch(self, prim: Primitive, param: int, req: _AgentRequest) -> Tuple[bool, str, int, bool]:
        """One primitive for the agent, outside self._lock. -> (success, reason, ticks, another primitive was
        dispatched meanwhile)."""
        before = req.request_id
        ret = self._execute_primitive_detail(prim, param, mode_motion=False)
        after = self._request_id
        preempted = after != before and after != (before + 1 if before < 0xFFFF else 1)
        req.request_id = after
        return ret[0], ret[1], ret[2], preempted

    def _agent_scratch_nav(self, req: _AgentRequest, pose: Pose) -> Navigator:
        """A throwaway Navigator: the travel anchor / correction / partial-travel rules are its methods, so the
        agent path runs the Navigator's own bookkeeping instead of a copy of it."""
        nav = Navigator(req.maze_map, NavMode.ESCAPE, pose)
        nav.pose_provisional = not req.certain    # anchor_travel_mismatch never promotes an untrusted pose
        return nav

    def _agent_turn(self, prim: Primitive, req: _AgentRequest) -> Tuple[bool, str, int]:
        if self._agent_preempted(req):
            self._agent_record(prim, "NOT_STARTED", "stopped before the turn started", req, req.pose,
                               req.certain, not req.certain)
            return False, "stopped before the turn started", 0
        success, reason, ticks, preempted = self._agent_dispatch(prim, 0, req)
        if not success:
            if reason in AGENT_NOT_DISPATCHED:
                self._agent_record(prim, "NOT_STARTED", f"turn was not started ({reason})", req, req.pose,
                                   req.certain, not req.certain)
                return False, f"turn was not started ({reason})", ticks
            # The robot may stand mid-turn: its heading is unknown. The old pose stays as the best estimate, untrusted,
            # and no autonomous mode may start on it until the owner places the robot (_heading_uncertain).
            if not self._agent_fold(req, req.pose, True, heading_uncertain=True):
                return False, AGENT_REPLACED_MESSAGE, ticks
            why = _agent_reason_text(reason)
            self._agent_record(prim, "HEADING_UNCERTAIN",
                               f"turn did not complete ({why}); the belief keeps the old heading as an estimate only",
                               req, req.pose, False, True)
            return False, f"turn did not complete ({why}); {AGENT_HEADING_UNCERTAIN}", ticks
        pose = {Primitive.TURN_L90: req.pose.turn_left(), Primitive.TURN_R90: req.pose.turn_right(),
                Primitive.TURN_180: req.pose.turn_180()}[prim]
        if not self._agent_fold(req, pose, False):
            return False, AGENT_REPLACED_MESSAGE, ticks
        note = " (a stop arrived during the turn)" if preempted else ""
        self._agent_record(prim, "DONE" if req.certain else "DONE_UNVERIFIED",
                           f"turn completed by the firmware; heading {req.pose.heading.label} -> {pose.heading.label}",
                           req, pose, req.certain, not req.certain)
        at = f"({pose.r},{pose.c}) facing {pose.heading.label}"
        if req.certain:
            return True, f"now at {at}{note}", ticks
        # Already untrusted (manual driving, an earlier move, a failed turn): one turn cannot buy the trust back.
        return True, f"now believed at {at}{note}; the position estimate is still unverified (place the car again " \
                     f"before an autonomous run)", ticks

    def _agent_record(self, action, outcome, reason, req: _AgentRequest, pose: Pose, certain: bool,
                      provisional: bool) -> None:
        """One record of an agent motion's outcome: the belief after the fold, with its trust. Caller never
        holds self._lock. Never raises."""
        try:
            self._record_decision(outcome, action, reason, pose, mode=self.nav_mode, decided_by="rule:agent_motion",
                                  pose_certain=certain, pose_provisional=provisional, maze_map=req.maze_map)
        except Exception as exc:  # noqa: BLE001 - a record must never change the answer
            self._why_warn(action, exc)

    def _agent_forward(self, cells: int, req: _AgentRequest) -> Tuple[bool, str, int]:
        nav = self._agent_scratch_nav(req, req.pose)
        ok, provisional, note, ticks, _ = self._agent_fwd_run(nav, cells, req)
        return self._agent_report(req, nav, req.pose.heading, ok, provisional, note, ticks,
                                  f"forward {cells} cell(s)", f"moved forward {cells} cell(s)")

    def _agent_move_back(self, req: _AgentRequest) -> Tuple[bool, str, int]:
        """One cell backwards: TURN_180, FWD_CELL 1, TURN_180 (validation guaranteed a certain pose and a
        known-OPEN edge behind). Nothing more moves once another dispatcher (a STOP) intervenes. The outcome
        messages avoid the word "back": the gateway maps it to its "can't see behind me" refusal."""
        facing = req.pose.heading.turn_180()
        nav = self._agent_scratch_nav(req, Pose(req.pose.r, req.pose.c, facing))
        success, reason, _, preempted = self._agent_dispatch(Primitive.TURN_180, 0, req)
        if not success:
            if reason in AGENT_NOT_DISPATCHED:
                return False, f"could not turn around ({reason})", 0
            if not self._agent_fold(req, req.pose, True, heading_uncertain=True):
                return False, AGENT_REPLACED_MESSAGE, 0
            return False, f"could not turn around ({_agent_reason_text(reason)}); {AGENT_HEADING_UNCERTAIN}", 0
        if preempted:
            # The about-face completed and a STOP landed: report where the car really stands, move nothing more.
            return self._agent_report(req, nav, facing, False, False,
                                      "a stop arrived while turning around; the car now faces " + facing.label,
                                      0, "reverse 1 cell", "")

        ok, provisional, note, ticks, stopped = self._agent_fwd_run(nav, 1, req)
        if not stopped and self._agent_preempted(req):
            note, stopped = note + "; a stop arrived after the move", True
        heading = facing
        heading_uncertain = False
        if stopped:
            pass    # a STOP arrived: the car stays facing backwards, the note says so
        elif not self.action_client.wait_for_server(timeout_sec=2.0):
            note += "; drive link unavailable before turning back"
        else:
            success, reason, _, preempted = self._agent_dispatch(Primitive.TURN_180, 0, req)
            if success:
                heading = req.pose.heading
            elif reason in AGENT_NOT_DISPATCHED:
                note += "; could not turn to the original heading again"
            else:
                provisional = True
                heading_uncertain = True
                note += "; the turn to the original heading did not complete, the heading is now uncertain"
        if heading != req.pose.heading:
            note = (note + "; " if note else "") + (
                f"the car is now believed to face {heading.label}" if heading_uncertain
                else f"the car now faces {heading.label}")
        return self._agent_report(req, nav, heading, ok and heading == req.pose.heading, provisional, note, ticks,
                                  "reverse 1 cell", "reversed 1 cell", heading_uncertain=heading_uncertain)

    def _agent_fwd_run(self, nav: Navigator, cells: int, req: _AgentRequest) -> Tuple[bool, bool, str, int, bool]:
        """One FWD_CELL(cells): at-rest front ruler, the primitive, then the navigation tick's travel bookkeeping.
        -> (advanced as commanded, the pose is now provisional, note, ticks, a STOP arrived). Caller never holds
        self._lock. The note never names the move: the reply leads with it."""
        pre_front = self._agent_pre_fwd_samples()
        pre_side = (self._recent_side_mm("L", since=self._last_done_t),     # this cell only, as in the tick
                    self._recent_side_mm("R", since=self._last_done_t))
        before_yaw = self._latest_yaw
        if self._agent_preempted(req):
            return False, False, "stopped before the move started", 0, True
        if self.front_require_samples and len(pre_front) < self.front_params.samples:
            # The Navigator samples a stream that has been running for a while; an agent request can be the first
            # thing after start-up. Without the at-rest reading the travel could not be checked: do not move.
            return False, False, ("was not started: the front sonar telemetry is silent, so the move could not "
                                  "be verified"), 0, False
        success, reason, ticks, preempted = self._agent_dispatch(Primitive.FWD_CELL, cells, req)
        if not success:
            ok, provisional, note = self._agent_fwd_failed(nav, cells, pre_front, reason)
        else:
            nav.tracker.set_pose(nav.pose.forward(cells))   # DONE: the commanded advance, until the ruler says otherwise
            ok, provisional, note = self._agent_fwd_verified(nav, cells, pre_front, pre_side, before_yaw, req)
        if preempted:
            note += "; a stop arrived during the move"
        return ok, provisional, note, ticks, preempted

    def _agent_pre_fwd_samples(self) -> List[Optional[float]]:
        """_pre_fwd_samples() gives up at once on a stream that has not produced a sample yet. Wait (bounded) for
        the telemetry first, then take the at-rest readings; a stream that stays silent still gives []."""
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            with self._range_lock:
                alive = bool(self._front_samples) and time.monotonic() - self._front_samples[-1][0] <= 1.0
            if alive:
                break
            time.sleep(0.05)
        return self._pre_fwd_samples()

    def _agent_fwd_failed(self, nav: Navigator, cells: int, pre_front: List[Optional[float]],
                          reason: str) -> Tuple[bool, bool, str]:
        """A FWD that did not report DONE is never assumed not to have moved: the Navigator's partial-travel
        evidence (front ruler, else the map's front bands) places the belief; what cannot be measured leaves it
        provisional."""
        if reason in AGENT_NOT_DISPATCHED:
            return False, False, f"was not started ({reason})"
        if reason == "LINK_LOST":
            # Link or ARM lost mid-move (E-STOP / DISARM included): nothing is measured or retried.
            return False, True, "was cut off (link lost or the robot is no longer ARMED)"
        why = _agent_reason_text(reason)
        post_front = self._post_fwd_samples()
        pre_med = _stable_median(pre_front, self.travel_params)
        post_med = _stable_median(post_front, self.travel_params)
        if pre_med is not None and post_med is not None:
            self.get_logger().info(
                f"[AGENT] failed-FWD ruler: pre={pre_med:.0f} mm post={post_med:.0f} mm "
                f"travelled={pre_med - post_med:.0f} mm")
        decided, advanced, _ = nav._resolve_partial_travel(pre_med, post_med, self.travel_params.pitch_mm)
        if nav.status == NavStatus.FAULT:
            return False, True, f"failed ({why}): {nav.fault_reason}"
        if not decided:
            return False, True, f"failed ({why}) and the distance travelled could not be measured"
        return False, False, f"stopped early ({why}); travelled {advanced} of {cells} cell(s)"

    def _agent_fwd_verified(self, nav: Navigator, cells: int, pre_front: List[Optional[float]],
                            pre_side: Tuple[Optional[float], Optional[float]],
                            before_yaw, req: _AgentRequest) -> Tuple[bool, bool, str]:
        """After a FWD DONE: the travel bookkeeping of the navigation tick, with the provisional latch R30b gave
        SCAN - a travel the ruler disagrees with and no map wall corroborates leaves the pose untrusted."""
        became = False
        notes: List[str] = []
        advanced = True
        post = self._post_fwd_samples()
        need = self.front_params.samples
        if self.travel_check_enabled and len(pre_front) >= need and len(post) >= need:
            verdict, k, detail = check_travel(pre_front, post, cells, self.travel_params)
            self.get_logger().info(f"[AGENT] travel verdict {verdict} k={k}: {detail}")
            if verdict == TravelVerdict.NO_DATA:
                if not self._agent_side_post_verified(nav, cells, pre_side):
                    self.travel_unverified += 1        # no usable ruler: counted, never guessed
                    if self._agent_deflected(before_yaw) or self._agent_lost_echo(pre_front, post):
                        became, notes = True, [f"travel unverified and the robot may have deflected ({detail})"]
            elif verdict == TravelVerdict.MISMATCH and k < 0:
                self.travel_unverified += 1            # the target opened up or changed: travel unverified
                became, notes = True, [f"front-range travel mismatch ({detail})"]
            elif verdict == TravelVerdict.MISMATCH:
                advanced, became, note = self._agent_travel_mismatch(nav, cells, k, pre_front, post, detail, req)
                notes = [note]
        if self.front_check_enabled:
            bad = (FrontVerdict.INCONSISTENT, FrontVerdict.NO_SAMPLES)
            verdict, detail = self._front_verdict(nav, post)
            if verdict in bad:
                self.get_logger().warn(f"[AGENT] front check after FWD failed ({detail}); re-sensing with STOP")
                self._agent_dispatch(Primitive.HALT, 0, req)
                verdict, detail = self._front_verdict(nav, self._post_fwd_samples())
                if verdict in bad:
                    self.front_check_failures += 1
                    notes.append(f"front range disagrees with the map after the move ({detail})")
                    became = True
        return advanced, became, "; ".join(notes)

    def _agent_travel_mismatch(self, nav: Navigator, cells: int, k: int, pre_front: List[Optional[float]],
                               post: List[Optional[float]], detail: str, req: _AgentRequest) -> Tuple[bool, bool, str]:
        """MISMATCH with k >= 0: a map-anchored correction, a trusted wall stop, or the provisional latch."""
        pitch = self.travel_params.pitch_mm
        pre_mm = _stable_median(pre_front, self.travel_params)
        post_mm = _stable_median(post, self.travel_params)
        anchor = (nav.anchor_travel_mismatch(cells, k, pre_mm, post_mm, pitch)
                  if pre_mm is not None and post_mm is not None else TravelAnchor.UNKNOWN)
        if anchor == TravelAnchor.CORRECT:
            # A hard correction needs a second, settled measurement: STOP, then measure again.
            self._agent_dispatch(Primitive.HALT, 0, req)
            post = self._post_fwd_samples()
            verdict, k2, detail2 = check_travel(pre_front, post, cells, self.travel_params)
            post_mm = _stable_median(post, self.travel_params)
            fixed = (verdict == TravelVerdict.MISMATCH and k2 == k and post_mm is not None
                     and nav.apply_travel_correction(cells, k))
            if fixed:
                self.travel_corrections += 1
                return False, False, f"the front ruler measured {k} cell(s), not {cells} ({detail2}); position corrected"
            return False, True, f"front-range travel is ambiguous after the move ({detail}; re-measured: {detail2})"
        if k == 0 and self._agent_wall_stop(nav, cells, pre_mm, post_mm):
            nav.apply_travel_correction(cells, 0)
            self.travel_corrections += 1
            return False, False, "did not advance: the front ruler shows the robot still on the starting cell"
        self.travel_unverified += 1
        # R30b: the commanded advance stays as the BEST estimate (the firmware said DONE), untrusted until re-anchored.
        return True, True, f"front-range correction withheld ({anchor}): {detail}"

    def _agent_wall_stop(self, nav: Navigator, cells: int, pre_mm: Optional[float], post_mm: Optional[float]) -> bool:
        """The navigation tick's 'trusted k=0 FWD mismatch' (R18 fix 3): DONE was reported, the ruler says the
        robot did not advance and the post reading sits on a physical wall. The map is left alone here."""
        if pre_mm is None or post_mm is None:
            return False
        start = nav.pose.forward(-cells)
        if not nav.map.is_inside(start.r, start.c):
            return False
        st, conf = nav.map.get_wall(start.r, start.c, start.heading)
        confirmed_wall = st == WallState.WALL and conf >= 0.8
        if st == WallState.OPEN:
            return post_mm < 400.0
        pitch = self.travel_params.pitch_mm
        return post_mm <= pitch + 150.0 and (post_mm <= 120.0 or confirmed_wall)

    def _agent_side_post_verified(self, nav: Navigator, cells: int,
                                  pre_side: Tuple[Optional[float], Optional[float]]) -> bool:
        """Front ruler silent: a side-sonar wall/gap step at the cell post verifies one cell of travel."""
        if not (self.side_post_check_enabled and cells == 1 and pre_side is not None):
            return False
        self._wait_fresh_side_sample(0.4)
        post_l = self._recent_side_mm("L", since=self._last_done_t)
        post_r = self._recent_side_mm("R", since=self._last_done_t)
        verified, side, _, _ = nav.verify_side_post_travel(
            pre_side[0], post_l, pre_side[1], post_r,
            start_pose=nav.pose.forward(-cells), target_pose=nav.pose, params=self.side_post_params)
        if verified:
            self.get_logger().info(f"[AGENT] travel verified by the {side} side-sonar post")
        return verified

    def _agent_deflected(self, before_yaw) -> bool:
        """The IMU heading changed by more than 15 deg over a move that should have been straight."""
        if before_yaw is None or self._latest_yaw is None:
            return False
        b = before_yaw[1] if isinstance(before_yaw, (tuple, list)) else before_yaw
        a = self._latest_yaw[1] if isinstance(self._latest_yaw, (tuple, list)) else self._latest_yaw
        return math.degrees(abs(math.remainder(a - b, 2 * math.pi))) > 15.0

    @staticmethod
    def _agent_lost_echo(pre: List[Optional[float]], post: List[Optional[float]]) -> bool:
        """A near echo before the move and none after it: the front sonar lost its target."""
        return any(v is not None and v > 500.0 for v in pre) and all(v is None for v in post)

    def _agent_report(self, req: _AgentRequest, nav: Navigator, heading: Direction, ok: bool, provisional: bool,
                      note: str, ticks: int, what: str, moved: str, heading_uncertain: bool = False) -> Tuple[bool, str, int]:
        """Fold the Navigator's cell with ``heading`` into the belief, then build the reply. ``what`` names the
        request, ``moved`` the same request carried out. A move that ran but left the position untrusted answers
        success=false: the gateway only relays the message of a failed call, and the owner must hear that the
        position is no longer to be trusted."""
        pose = Pose(nav.pose.r, nav.pose.c, heading)
        if not self._agent_fold(req, pose, provisional, heading_uncertain=heading_uncertain):
            return False, AGENT_REPLACED_MESSAGE, ticks
        trusted = req.certain and not provisional
        outcome = (("DONE" if trusted else "DONE_UNVERIFIED") if ok else
                   "PROVISIONAL" if provisional else "NOT_STARTED" if note.startswith("was not started") else "STOPPED")
        self._agent_record(
            "MOVE_BACK" if what.startswith("reverse") else "FWD_CELL", outcome,
            note or (moved if ok else f"{what}: stopped"), req, pose, trusted, not trusted)
        at = f"({pose.r},{pose.c}) facing {pose.heading.label}"
        if ok and not provisional:
            if not req.certain:    # already untrusted (manual driving, an earlier move): one move cannot fix that
                return True, f"{moved}; the position estimate is still unverified (believed at {at})" + self._agent_heading_note(req), ticks
            return True, f"{moved}; now at {at}" + (f" ({note})" if note else ""), ticks
        if ok:
            return False, (f"{moved}; {note}. The position estimate is now unverified: place the car again "
                           f"before trusting the position (believed at {at})"), ticks
        if provisional:
            return False, (f"{what}: {note}; the position is now uncertain: place the car again before an "
                           f"autonomous run (believed at {at})"), ticks
        return False, f"{what}: {note}; believed at {at}" + self._agent_heading_note(req), ticks

    @staticmethod
    def _agent_heading_note(req: _AgentRequest) -> str:
        """"...; the heading is still uncertain since an earlier failed turn" when that is the case."""
        return (" (the heading is still uncertain since an earlier failed turn: no autonomous run will start until "
                "the robot is placed again)") if req.heading_uncertain else ""

    def _agent_fold(self, req: _AgentRequest, pose: Optional[Pose], provisional: bool,
                    heading_uncertain: bool = False) -> bool:
        """Fold the outcome into the belief under self._lock. ``pose`` None keeps the current belief cell.
        ``heading_uncertain``: a turn did not complete, so the facing is unknown until the robot is placed.
        False: the robot was re-placed (realign) or lost its heading frame during the move - nothing folded."""
        with self._lock:
            if self.realign_count != req.realign_count or not self._heading_frame_valid:
                return False
            if pose is None:
                pose = self._belief_pose
            certain = req.certain and not provisional
            self._belief_pose = pose
            self._manual_pose_rebase(pose, keep_invalid=not certain)    # the manual dead-reckon restarts here
            if heading_uncertain:
                self._heading_uncertain = True
            if self.navigator is not None:
                # A finished Navigator keeps publishing nav.pose: it must agree with the belief.
                self.navigator.tracker.set_pose(pose)
                if provisional:
                    self.navigator.pose_provisional = True
            return True

    def _handle_start(self, request, response):
        """/maze/start (backward compatible): micromouse = explore to the goal cells via the Navigator."""
        with self._lock:
            try:
                response.message = self._start_navigation("MICROMOUSE", self.goal_config.target_cells)
                response.success = True
            except ValueError as exc:
                response.success, response.message = False, str(exc)
                self._note_owner("REFUSED", f"MICROMOUSE refused: {exc}")
        return response

    def _note_owner(self, outcome: str, reason: str) -> None:
        """Caller holds self._lock. One record of an user request (a mode stopped, switched or refused)."""
        try:
            self._record_decision(outcome, "AUTONOMY", reason, self._belief_pose, mode=self.nav_mode,
                                  decided_by="rule:autonomy_start", pose_certain=self._manual_pose_valid,
                                  maze_map=self.maze_map)
        except Exception as exc:  # noqa: BLE001 - a record must never change the answer
            self._why_warn("AUTONOMY", exc)

    def _teardown_to_manual_locked(self, stopped_note: str) -> None:
        """Caller holds self._lock. Fold any running navigator into the manual-mode belief and park.

        A motion primitive still executing is CUT by design: the caller raises _cancel_in_flight so
        the primitive's wait loop cancels the goal (the bridge turns the cancel into a STOP preempt:
        motors zero now, robot stays ARMED), and _release_navigator_pose keeps the pose untrusted
        because the cut move's verdict has not landed yet."""
        had_navigator = self.navigator is not None
        self._release_navigator_pose()     # keeps a pose that was already untrusted untrusted
        self._running = False
        self._stop_pending = True
        self._cancel_in_flight = True      # the autonomy loop's in-flight primitive (if any) must park now
        self.stage = "IDLE"
        self.nav_mode = "MANUAL"
        self.nav_goal = None
        self.navigator = None
        if had_navigator:
            self._note_owner("STOPPED", stopped_note + self._pose_trust_note())

    def _owner_stop_locked(self) -> Tuple[bool, str]:
        """Caller holds self._lock. The owner's plain stop for ANY mode (the /maze/stop body, and the
        agent's HALT while a mode runs). A scan parks through its own stopping stage; every other mode
        tears down to MANUAL with the in-flight primitive cancelled (clean park, no fault)."""
        if self.nav_mode == "SCAN":
            return self._request_scan_stop()
        self._teardown_to_manual_locked("maze solving stopped by the owner; manual driving from here")
        return True, "Autonomous maze solving stopped"

    def _handle_stop(self, request, response):
        with self._lock:
            self._resume_request = None
            response.success, response.message = self._owner_stop_locked()
        return response

    def _publish_geometry(self) -> None:
        msg = String()
        msg.data = json.dumps(self.geometry.to_dict(), sort_keys=True)
        self.pub_geometry.publish(msg)

    def _handle_configure(self, request, response):
        """/brain/configure: the owner's maze (rows, columns, cell size). Rebuilds the map and every distance rule,
        publishes /maze/geometry (bridge -> firmware) and saves it. Refused while a run is active."""
        rows, cols = int(request.rows), int(request.cols)
        inner, wall = float(request.inner_mm), float(request.wall_mm)
        if rows <= 0 or cols <= 0 or inner <= 0:
            response.success, response.message = True, json.dumps(self.geometry.to_dict(), sort_keys=True)
            return response
        geom = MazeGeometry(rows=rows, cols=cols, inner_mm=round(inner, 1), wall_mm=round(wall if wall > 0 else 15.0, 1))
        problem = geom.validate()
        if problem:
            response.success, response.message = False, problem
            return response
        with self._lock:
            if self._running or self.stage in ("SCAN_STOPPING",):
                response.success, response.message = False, "stop the current run before changing the maze"
                return response
            changed_size = (geom.rows, geom.cols) != (self.height, self.width)
            self.height, self.width = geom.rows, geom.cols
            self.cell_inner, self.cell_pitch = geom.inner_mm / 1000.0, geom.pitch_mm / 1000.0
            self._pitch_error = ""
            self._pitch_source = "owner configuration"
            self._apply_geometry_params()
            self.maze_map = MazeMap(self.height, self.width, known_border=False)
            self.goal_config = GoalConfig.center_2x2(self.height, self.width)
            self.navigator, self.scan, self._scan_path = None, None, None
            self._resume_request = None
            self.nav_mode, self.nav_goal = "MANUAL", None
            self.stage, self.fault_reason = "IDLE", ""
            pose = self._belief_pose
            if not (0 <= pose.r < self.height and 0 <= pose.c < self.width):
                pose = Pose(min(pose.r, self.height - 1), min(pose.c, self.width - 1), pose.heading)
                self._belief_pose = pose
                self._manual_pose_rebase(pose, keep_invalid=True)   # outside the new grid: place the car again
            self.start_pose = pose
            self.explorer = Explorer(self.maze_map, self.goal_config, start_pose=pose)
            self._note_locked("MAZE_CONFIGURED", "SETUP",
                              f"maze set to {geom.rows}x{geom.cols}, cell {geom.inner_mm:.0f} mm inside + "
                              f"{geom.wall_mm:.0f} mm wall (pitch {geom.pitch_mm:.0f} mm)"
                              + ("; map cleared" if changed_size else "; map cleared for the new cell size"),
                              pose, mode="MANUAL", decided_by="rule:owner_configure", pose_certain=True,
                              maze_map=self.maze_map)
        self._publish_geometry()
        self._save_state_now()
        self.get_logger().info(f"[SETUP] maze configured: {geom.to_dict()}")
        response.success, response.message = True, json.dumps(self.geometry.to_dict(), sort_keys=True)
        return response

    REALIGN_YAW_MAX_AGE_S = 1.0   # an /imu yaw older than this is not the car's present facing

    def _handle_realign(self, request, response):
        """/brain/realign: tell the brain where the robot PHYSICALLY stands (cell + facing).

        DISARMED: the next DISARMED->ARM makes this facing the firmware's k=0. ARMED (owner decision 2026-12-09:
        the car is always armed): the firmware frame stays, and the gyro's present cardinal k maps it,
        maze = (ref - k) mod 4, so ref = (facing + k) mod 4. Refused while a run is still moving the car.
        Resets belief pose, heading frame and fault; keeps the learned map (walls are world-fixed). Never changes
        anything on refusal."""
        row, col, heading = int(request.start_row), int(request.start_col), int(request.start_heading)
        with self._lock:
            armed_k = None
            if self._fw_state != "DISARMED":
                if self._fw_state != "ARMED":
                    response.success = False
                    response.message = (f"realign refused: the car is {self._fw_state or 'unknown (not connected)'}; "
                                        "check that it is switched on and connected, then try again")
                    return response
                if self._running or self.stage == "SCAN_STOPPING":
                    response.success = False
                    response.message = "realign refused: a run is still stopping; try again in a moment"
                    return response
                yaw = self._latest_yaw
                if yaw is None or time.monotonic() - yaw[0] > self.REALIGN_YAW_MAX_AGE_S:
                    response.success = False
                    # The last state stays "ARMED" after the link drops, so a stale yaw usually means no data at all.
                    response.message = ("realign refused: no fresh heading from the car (it is not sending data); "
                                        "check that it is switched on and on the hotspot, then try again")
                    return response
                armed_k = int(round(yaw[1] / (math.pi / 2))) % 4
            if heading not in range(4):
                response.success, response.message = False, "start_heading must be 0=N, 1=E, 2=S or 3=W"
                return response
            if not self.maze_map.is_inside(row, col):
                response.success = False
                response.message = (f"cell ({row},{col}) is outside the {self.height}x{self.width} maze "
                                    f"(row 0..{self.height - 1}, col 0..{self.width - 1})")
                return response
            self._running = False
            self._stop_pending = False       # disarmed: nothing to stop
            self._resume_request = None      # the owner placed the car: an interrupted run is not continued
            self.navigator = None
            self.nav_mode, self.nav_goal = "MANUAL", None
            self.stage, self.fault_reason = "IDLE", ""
            self.start_pose = Pose(r=row, c=col, heading=Direction(heading))
            self._belief_pose = self.start_pose
            self._manual_pose_rebase(self.start_pose)   # placed by the owner: trusted again
            self._latest_obs = None
            if armed_k is None:
                self.arm_heading_reference = self.start_pose.heading
                self._ever_armed = False
                self._disarmed_before_first_arm = True
            else:
                self.arm_heading_reference = Direction((heading + armed_k) % 4)
                self._ever_armed = True
            self._disarmed_after_arm = False
            self._heading_frame_valid = True
            self._heading_frame_error = ""
            self._scan_pose_needs_realign = False
            self._heading_uncertain = False    # the owner declared the facing: it is known again
            self.realign_count += 1
            self._note_locked(
                "ROBOT_PLACED", "RECOVER",
                f"robot placed by the owner at ({row},{col}) facing {Direction(heading).label}: pose trusted again; "
                + ("the next DISARMED->ARM defines this heading as the firmware reference" if armed_k is None else
                   f"armed: firmware k={armed_k} is this heading"), self.start_pose,
                mode="MANUAL", decided_by="rule:owner_realign", pose_certain=True, maze_map=self.maze_map)
        self.get_logger().info(f"realigned: robot placed at ({row},{col}) facing {Direction(heading).label}; "
                               + ("the next DISARMED->ARM defines this heading as firmware k=0" if armed_k is None
                                  else f"armed, firmware k={armed_k} -> arm_ref {self.arm_heading_reference.label}"))
        self._save_state_now()
        response.success = True
        response.message = f"placed at ({row},{col}) facing {Direction(heading).label}; pick a mission"
        return response

    def _request_scan_stop(self) -> tuple[bool, str]:
        """Caller holds the lock. The active action loop observes SCAN_STOPPING."""
        if self.nav_mode != "SCAN" or self.stage not in ("SCANNING", "SCAN_STOPPING", "SCAN_PAUSED"):
            return False, "No active scan to stop"
        if self.stage == "SCANNING":
            self._running = False
            self.stage = "SCAN_STOPPING"
        return True, self.stage

    def _handle_set_autonomy(self, request, response):
        """Validate and start an owner mode, or request Scan cancellation."""
        mode = (request.mode or "").strip().upper()
        with self._lock:
            if mode == "SCAN_STOP":
                response.success, response.message = self._request_scan_stop()
                return response
            if mode == "MANUAL":
                if self.stage in ("SCANNING", "SCAN_STOPPING"):
                    response.success, response.message = False, "Stop scanning before starting manual control"
                    self._note_owner("REFUSED", "MANUAL refused: stop scanning before starting manual control")
                    return response
                # Keeps a pose that manual driving already invalidated (or that the run left provisional,
                # or that an in-flight move may cut) untrusted: this used to re-trust a stale cell
                # (AI-agent step (b), open risk 6 + R32 BUG-2). Same teardown as /maze/stop: the mode's
                # in-flight primitive is cancelled into a firmware STOP preempt, so the robot parks.
                self._teardown_to_manual_locked("switched to manual control; manual driving from here")
                response.success, response.message = True, "Manual control (autonomy stopped)"
                return response
            if mode not in ("ESCAPE", "A_TO_B", "SCAN"):
                response.success, response.message = False, f"unknown mode '{request.mode}' (ESCAPE | A_TO_B | SCAN | MANUAL)"
                return response
            try:
                if mode == "A_TO_B":
                    goal = (int(request.goal_row), int(request.goal_col))
                    response.message = self._start_navigation("A_TO_B", [goal])
                else:
                    response.message = self._start_navigation(mode, None)
            except ValueError as exc:
                response.success, response.message = False, str(exc)
                # Every autonomy refusal must be visible in the log (S-MIX 2026-11-19:
                # three runs died in a silent 400 that only the web banner showed).
                self.get_logger().warn(f"autonomy {mode}"
                                        + (f" goal=({request.goal_row},{request.goal_col})" if mode == 'A_TO_B' else '')
                                        + f" REFUSED: {exc}")
                self._note_owner("REFUSED", f"{mode} refused: {exc}")
                return response
            response.success = True
        return response

    def _pose_trust_note(self) -> str:
        """'' when the belief pose is trusted; else what is wrong with it and what the owner must do."""
        if self._manual_pose_valid:
            return ""
        if self._heading_uncertain:
            return "; the heading is uncertain after a failed turn: place the car again before an autonomous run"
        return ("; the pose is NOT trusted (manual driving, or a move the ruler could not verify): autonomy will "
                "re-anchor it by sonar or refuse; place the car again if it is wrong")

    def _current_pose(self) -> Pose:
        return self.navigator.pose if self.navigator is not None else self._belief_pose

    def _handle_solve(self, request, response):
        with self._lock:
            path = find_shortest_path(
                self.maze_map,
                (self._current_pose().r, self._current_pose().c),
                self.goal_config.target_cells,
                treat_unknown_as_open=True,
            )
            response.success = path is not None and len(path) > 0
            path_len = len(path) if path else 0
            response.message = f"Path cells: {path_len}, Goal cells: {len(self.goal_config.target_cells)}"
        return response

    def _execute_primitive_action(self, prim: Primitive, param: int) -> bool:
        return self._execute_primitive_detail(prim, param)[0]

    def _execute_primitive_detail(self, prim: Primitive, param: int, *, scan_motion: bool = False,
                                  mode_motion: bool = True) -> Tuple[bool, str, int]:
        """Sends primitive goal to bridge action server, blocks until complete. -> (success, reason, ticks).
        mode_motion: dispatched by the autonomy loop for the running mode (the default). The agent
        paths pass False: a plain owner stop cancels the MODE's in-flight primitive, never the
        agent's own (which _agent_halt preempts explicitly)."""
        self._motion_active = True
        self._motion_prim = prim
        if prim != Primitive.HALT:
            self._expected_fore_aft_offset.clear()
            self._clamp_counts.clear()
        try:
            return self._execute_primitive_detail_inner(prim, param, scan_motion=scan_motion,
                                                        mode_motion=mode_motion)
        finally:
            self._last_done_t = time.monotonic()    # front readings before this are from a moving robot
            self._motion_active = False
            self._motion_prim = None

    def _execute_primitive_detail_inner(self, prim: Primitive, param: int, *, scan_motion: bool = False,
                                        mode_motion: bool = True) -> Tuple[bool, str, int]:
        if self._closed:
            return False, SHUTDOWN_REASON, 0       # the node is shutting down: never send a primitive
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("ExecutePrimitive action server unavailable (bridge down?)")
            return False, "LINK_LOST", 0

        goal_msg = ExecutePrimitive.Goal()
        goal_msg.request_id = self._next_request_id()
        goal_msg.primitive_type = PRIMITIVE_TYPE_MAP.get(prim, 5)
        goal_msg.param = param

        if scan_motion:
            with self._lock:
                if self.stage != "SCANNING":
                    return False, "SCAN_NOT_DISPATCHED"
                send_goal_future = self.action_client.send_goal_async(goal_msg)
        else:
            send_goal_future = self.action_client.send_goal_async(goal_msg)
        t_end = time.time() + 5.0
        while not send_goal_future.done() and time.time() < t_end and not self._closed:
            time.sleep(0.02)
        if self._closed:
            return False, SHUTDOWN_REASON, 0

        if not send_goal_future.done():
            self.get_logger().error("Timeout sending primitive goal")
            return False, "timeout sending goal", 0

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Primitive goal rejected by server")
            return False, "goal rejected", 0

        get_result_future = goal_handle.get_result_async()
        cancel_sent = False
        # How long the firmware may take: 15 s for a 1-cell FWD or a turn (unchanged), cells x per-cell budget +
        # the align phase for the agent's multi-cell FWD (core/motion_budget.py; the firmware's own deadline).
        t_res_end = time.time() + result_wait_s(prim, max(1, int(param)), pitch_mm=self.travel_params.pitch_mm)
        while not get_result_future.done() and time.time() < t_res_end:
            if self._closed:
                return False, SHUTDOWN_REASON, 0   # node shutting down: stop waiting (no new command is sent)
            if not cancel_sent and (
                    (scan_motion and self.stage == "SCAN_STOPPING")
                    or (mode_motion and self._cancel_in_flight)):
                # A plain owner stop tore the mode down while this primitive runs (R32 BUG-3): cancel
                # the goal. The bridge turns the cancel into a STOP on the wire and the firmware
                # preempts at once (motors zero now, robot stays ARMED, this primitive ends
                # FAILED(DISARMED_ABORT)) - the robot parks instead of driving the move out.
                goal_handle.cancel_goal_async()
                cancel_sent = True
                self._cancel_in_flight = False
            time.sleep(0.02)
            # The bridge process died or lost the robot link mid-primitive (E2E S4: SIGKILL). The bridge
            # republishes /robot_state continuously while connected, so a silent topic = no path to the robot.
            # DDS discovery of a dead process can take ~20 s (lease), so the action-server status is no
            # proof; do not wait out the 15 s result timeout -> LINK_LOST, FAULT now (never retried).
            last = self._robot_state_topic_t
            if last is not None and time.monotonic() - last > self.bridge_silent_s:
                self.get_logger().error(
                    f"no /robot_state for {time.monotonic() - last:.1f} s during a primitive: bridge or link lost")
                return False, "LINK_LOST", 0
            if self._fw_state and self._fw_state != "ARMED":
                if self._fw_state == "FAULT_ESTOP":
                    self.fault_reason = "E-STOP: the car is stopped. Press a mission to continue from here, or place it again."
                    self.stage = "FAULT"
                    self.get_logger().error(f"robot state transitioned to FAULT_ESTOP: {self.fault_reason}")
                    return False, "LINK_LOST", 0
                self.get_logger().error(
                    f"robot state transitioned to {self._fw_state} during primitive: link lost / disarmed")
                return False, "LINK_LOST", 0
        if not get_result_future.done():
            self.get_logger().error("Timeout waiting for primitive result")
            return False, "TIMEOUT", 0

        action_result = get_result_future.result()
        res = action_result.result
        ticks = getattr(res, "ticks_traveled", 0)
        if res.success:
            return True, "", ticks
        self._last_reason_code = int(res.reason)
        if int(res.reason) == LINK_LOST_REASON:
            return False, "LINK_LOST", ticks
        if scan_motion and action_result.status == GoalStatus.STATUS_CANCELED:
            return False, "SCAN_CANCELLED" if int(res.reason) else "SCAN_NOT_DISPATCHED", ticks
        return False, f"TIMEOUT/FAILED reason={int(res.reason)}", ticks

    def _wait_fresh_obs(self, timeout: float) -> bool:
        """Wait for a CELL_OBS that arrived after the last consumed one (latched in _latest_obs)."""
        end = time.time() + timeout
        while time.time() < end:
            if self._latest_obs is not None:
                return True
            time.sleep(0.02)
        return self._latest_obs is not None

    def _resense(self) -> bool:
        """Get fresh walls: wait for CELL_OBS; on timeout force one via STOP (STOP -> DONE -> CELL_OBS),
        up to `resense_attempts` times (link jitter can delay a frame)."""
        self._wait_fresh_front_sample(0.6)
        if self._wait_fresh_obs(self.obs_wait_s):
            return True
        for attempt in range(self.resense_attempts):
            self.get_logger().warn(f"no CELL_OBS; forcing a re-sense with a STOP primitive ({attempt + 1}/{self.resense_attempts})")
            self._execute_primitive_action(Primitive.HALT, 0)
            if self._wait_fresh_obs(self.obs_wait_s):
                return True
        return False

    def _navigation_tick(self):
        """One iteration of ESCAPE / A_TO_B: observe -> plan -> execute -> commit."""
        with self._lock:
            nav = self.navigator
            if nav is None or not self._running:
                return
            obs = self._latest_obs
            self._latest_obs = None
            recentre_nav = None
            lateral_nav = None
            if nav.mode == NavMode.SCAN and not nav.done and (
                    not nav.pose_certain
                    or (obs is not None and not nav.tracker.validate_observation(nav.map, obs))):
                lateral_nav = nav
            pose_key = (nav.pose.r, nav.pose.c, int(nav.pose.heading))
            is_clamped_look = (
                self._clamp_counts.get(pose_key, 0) > 0
                or getattr(nav, "clamped_recentre_looks", 0) > 0
            )
            if (nav.mode == NavMode.SCAN and not nav.pose_certain
                    and not is_clamped_look and not nav.pose_provisional
                    and self._side_check_now(nav) is True):
                if self._fa_allows_certain():
                    nav.pose_certain = True
                    self.get_logger().info("[POSE] certain=True reason=side ranges centred against mapped/unknown sides")
                else:
                    # R34: centred sides say nothing about fore-aft; with sigma_fa at/above the gate the pose stays
                    # uncertain and the re-centre path below fixes fore-aft against the next near wall.
                    self._withhold_certain(nav, "side ranges centred")
            if nav.mode == NavMode.SCAN and not nav.pose_certain:
                cell_key = (nav.pose.r, nav.pose.c)
                if getattr(self, "_scan_recentre_cell", None) != cell_key:
                    self._scan_recentre_cell = cell_key
                    self._scan_recentre_tries = {}
                tries = getattr(self, "_scan_recentre_tries", None)
                if not isinstance(tries, dict):
                    tries = {}
                    self._scan_recentre_tries = tries
                if tries.get(pose_key, 0) < 1 and self._clamp_counts.get(pose_key, 0) == 0:
                    recentre_nav = nav          # F7: budget consumed below, only if the fore-aft branch runs          # executed AFTER the lock is released (the primitive path re-takes
                    self._latest_obs = None     # self._lock -> calling it here deadlocked the brain: replay 1795237922)
        if lateral_nav is not None and self._try_lateral_recentre(lateral_nav):
            with self._lock:
                self._latest_obs = None      # re-sense after the in-place correction
            return
        if recentre_nav is not None:
            rkey = (recentre_nav.pose.r, recentre_nav.pose.c, int(recentre_nav.pose.heading))
            if not isinstance(getattr(self, "_scan_recentre_tries", None), dict):
                self._scan_recentre_tries = {}
            self._scan_recentre_tries[rkey] = self._scan_recentre_tries.get(rkey, 0) + 1
            # Only readings taken since the last primitive ended: a 1.2 s window alone still held echoes from before
            # the preceding turn, and their median with the settled ones (426 & 61 mm -> 243 mm) read as a +167 mm
            # offset, clamping a centred robot (the same scan then decided differently run to run).
            front_mm = self._recent_front_mm(since=self._last_done_t)
            bound = self._recentre_bound_for_pose(recentre_nav.pose, front_mm)
            # Only a near, valid front echo (up to firmware RECENTER_MAX_FRONT_MM) can drive a fore-aft re-centre.
            # Keep the OPEN-edge exclusion only below open_min_mm (350 mm): an echo inside the current cell on a known
            # OPEN edge is a doorway/corner graze or map contradiction, whereas 350..570 mm sees the k=1 wall beyond it.
            edge_is_open = False
            if hasattr(recentre_nav, "map"):
                st, _ = recentre_nav.map.get_wall(recentre_nav.pose.r, recentre_nav.pose.c, recentre_nav.pose.heading)
                if st == WallState.OPEN:
                    edge_is_open = True
            max_front = float(getattr(self, "recentre_max_front_mm", 570.0))
            is_near_front = (front_mm is not None and front_mm <= max_front
                             and classify_front_reading(front_mm, self.band_params) != FrontClass.DEAD
                             and not (edge_is_open and front_mm < self.band_params.open_min_mm))

            if (is_near_front and front_mm <= 600.0
                    and abs(fold_offset_mm(front_mm, self.band_params)) <= bound
                    and self._recentre_attempts.get((recentre_nav.pose.r, recentre_nav.pose.c,
                                                     int(recentre_nav.pose.heading)), 0) < self.recentre_max_attempts):
                self._request_fore_aft_recentre(
                    recentre_nav, front_mm,
                    why="pose uncertain: the side ranges do not confirm the centring, the front echo measures the offset")
            else:
                if is_near_front and abs(fold_offset_mm(front_mm, self.band_params)) > bound:
                    recentre_nav.pose_provisional = True
                    recentre_nav.pose_certain = False
                    recentre_nav.clamped_recentre_looks = 1
                    if getattr(recentre_nav, "scan", None) is not None:
                        recentre_nav.scan.clamped_recentre_looks = 1
                        recentre_nav.scan.pose_provisional = True
                    k = (recentre_nav.pose.r, recentre_nav.pose.c, int(recentre_nav.pose.heading))
                    self._clamp_counts[k] = self._clamp_counts.get(k, 0) + 1
                    self.get_logger().warn(
                        f"[SCAN] re-centre clamp (attempt {self._clamp_counts[k]}): front {front_mm:.0f} mm implies "
                        f"fore-aft offset {fold_offset_mm(front_mm, self.band_params):+.0f} mm > {bound:.0f} mm bound; no motion, pose provisional; "
                        f"handing control to Markov recovery")
                    self._why("RECENTER_CLAMP", "PROVISIONAL",
                              f"pose uncertain: front echo {front_mm:.0f} mm implies a fore-aft offset of "
                              f"{fold_offset_mm(front_mm, self.band_params):+.0f} mm, beyond the {bound:.0f} mm bound "
                              f"(clamp {self._clamp_counts[k]}): no motion, pose provisional, Markov recovery decides",
                              recentre_nav, decided_by="rule:recentre_bound",
                              acoustic=AcousticEvidence(front_mm=front_mm, front_state="echo"))
                else:
                    self.get_logger().info("[POSE] uncertain: no near front echo to re-centre on; next look stays uncertain")
            return
        with self._lock:
            if self.navigator is not nav or not self._running:
                return
            if getattr(self, "_last_turn_backoff_mm", 0.0) >= 30.0 and getattr(nav, "scan", None) is not None:
                nav.scan.record_probe(nav.pose.r, nav.pose.c, nav.pose.heading, displaced_mm=self._last_turn_backoff_mm)
                self._last_turn_backoff_mm = 0.0
            nav.sigma_fa = self._fa.sigma_mm   # the look gate judges the fore-aft sigma as it is now (re-centres move it)
            nav.sigma_lat = self._fa.sigma_lat_mm
            nav.recent_front_mm, nav.blanking_active = self._front_guard_state(self._last_done_t)
            action = nav.step(obs)
            if getattr(nav, "markov_log", None):
                for line in nav.markov_log:
                    self.get_logger().info(line)
                nav.markov_log.clear()
            self._belief_pose = nav.pose
            pose_lines = getattr(nav, "pose_log", None)
            if pose_lines:
                for line in pose_lines:
                    self.get_logger().info(line)
                pose_lines.clear()
            edge_lines = []
            if nav.mode == NavMode.SCAN and getattr(nav, "scan", None) is not None:
                edge_lines = list(nav.scan.edge_log)
                for line in edge_lines:
                    self.get_logger().info(f"[SCAN EDGE] {line} pose=({nav.pose.r},{nav.pose.c},{nav.pose.heading.label}) "
                                           f"certain={nav.pose_certain}")
                    if "demoted to UNKNOWN by the completion gate" in line:
                        # The re-look of a gate-demoted wall gets a fresh re-centre chance (replay 1795243068 seed
                        # 944486: the re-look was taken still uncertain -> INCOMPLETE at 100 % coverage).
                        self._scan_recentre_tries = {}
                        self._scan_recentre_cell = None
                nav.scan.edge_log.clear()
                unresolved = nav.scan._open_unresolved()
                if unresolved and nav.scan.reason != self._reported_unresolved:
                    self._reported_unresolved = nav.scan.reason
                    self.get_logger().warn(f"[SCAN] edge UNRESOLVED (parked, never OPEN): {nav.scan.reason}")
            if nav.mode == NavMode.SCAN:
                dec = getattr(nav, "last_scan_decision", None)
                dec_str = f"outcome={dec.outcome.name} action={action.primitive} count={action.count}" if dec else f"action={action.primitive} count={action.count}"
                if dec and getattr(dec, "reason", None):
                    dec_str += f" reason='{dec.reason}'"
                self.get_logger().info(f"[SCAN] decision: {dec_str}")
            # Why-feed: the edges the map stopped trusting, then the Markov recovery (it ran inside step()),
            # then the decision step() ended on.
            self._record_edge_trust(nav, edge_lines)
            self._record_markov_events(nav)
            self._record_step_decision(nav, action, obs, edge_lines)
            if nav.done:
                self._finish_navigation(nav)
                return
            wants_reobserve = nav.wants_reobserve

        if action.primitive == Primitive.HALT:
            if wants_reobserve:
                if nav.mode == NavMode.SCAN:
                    self._wait_fresh_front_sample(0.6)
                    front_st = self._recent_front_state()
                    front_mm = self._recent_front_mm()
                    with self._range_lock:
                        front_sample_count = len([v for t, v in self._front_samples if t >= time.monotonic() - 1.2])
                    # Blanking is ONLY physical obstacle deadband (sensor <= 20 mm against obstacle)
                    is_blanking = (front_mm is not None and front_mm <= 20.0)
                    med_str = f"{front_mm:.1f} mm" if front_mm is not None else "None"
                    is_head_on_blind = (
                        front_st is not None and (front_st[0] == "blind" or is_blanking)
                    )
                    dr, dc = nav.pose.heading.delta
                    facing_border = not nav.map.is_inside(nav.pose.r + dr, nav.pose.c + dc)
                    from echomaze_brain.core.scan_explorer import _edge
                    edge_key = _edge(nav.pose.r, nav.pose.c, nav.pose.heading)
                    is_unresolved = (
                        hasattr(nav, "scan")
                        and nav.scan is not None
                        and edge_key in getattr(nav.scan, "_unresolved_non_frontier", set())
                    )

                    if is_blanking:
                        self._blanking_reobserve_count += 1
                        self.get_logger().info(
                            f"[SCAN] front blanking deadband (<= 20 mm, look {self._blanking_reobserve_count}/3, "
                            f"raw median={med_str}, samples={front_sample_count})"
                        )
                        time.sleep(self.front_settle_s)
                        if self._blanking_reobserve_count >= 3:
                            self.get_logger().warn(
                                f"[SCAN] front blanking unresolved after retries (raw median={med_str}, samples={front_sample_count}); terminating scan"
                            )
                            with self._lock:
                                nav.fault_reason = "front blanking unresolved after retries"
                                nav.status = NavStatus.SCAN_INCOMPLETE
                                self._finish_navigation(nav)
                            return
                    else:
                        self._blanking_reobserve_count = 0
                        if front_st is not None and front_st[0] == "blind":
                            self.get_logger().info(
                                f"[SCAN] front no echo (open corridor / exit, raw median={med_str}, samples={front_sample_count})"
                            )
                    pose_key = (nav.pose.r, nav.pose.c, int(nav.pose.heading))
                    if (front_mm is not None
                            and classify_front_reading(front_mm, self.band_params) == FrontClass.AMBIGUOUS
                            and self._clamp_counts.get(pose_key, 0) == 0):
                        # Pose-ambiguous front reading (batch-7 A2): re-centre instead of re-looking at the same pose.
                        if not self._request_fore_aft_recentre(
                                nav, front_mm, why="re-observe refused: the front echo is neither a wall nor open"):
                            # Unsupported clamp: hand control to navigator's provisional/Markov path.
                            # Take fresh CELL_OBS so navigator steps with provisional pose on the next tick!
                            self._execute_primitive_action(Primitive.HALT, 0)
                            observed = self._wait_fresh_obs(self.obs_wait_s)
                            return
                    else:
                        self._execute_primitive_action(Primitive.HALT, 0)
                    observed = self._wait_fresh_obs(self.obs_wait_s)
                else:
                    observed = self._resense()
                if nav.mode == NavMode.SCAN and self.stage != "SCANNING":
                    return
                if observed:
                    self._reobserve_timeouts = 0
                else:
                    self._reobserve_timeouts += 1
                    if self._reobserve_timeouts >= 3:
                        with self._lock:
                            nav.fault_reason = "no fresh CELL_OBS after re-sensing"
                            nav.status = NavStatus.SCAN_INCOMPLETE if nav.mode == NavMode.SCAN else NavStatus.FAULT
                            self._finish_navigation(nav)
            else:
                self._wait_fresh_obs(0.2)
            return

        self._blanking_reobserve_count = 0

        if nav.mode == NavMode.SCAN and action.primitive == Primitive.FWD_CELL:
            here = (nav.pose.r, nav.pose.c)
            if here != self._scan_recentered_cell:
                left_mm = self._recent_side_mm("L")
                right_mm = self._recent_side_mm("R")
                if (left_mm is not None and left_mm < 50.0) or (right_mm is not None and right_mm < 50.0):
                    self._scan_recentered_cell = here
                    self.get_logger().info(
                        f"SCAN lateral drift detected (L={left_mm} mm, R={right_mm} mm < 50 mm); "
                        f"executing in-place turn re-centre before FWD"
                    )
                    if left_mm is not None and left_mm < 50.0:
                        self._execute_primitive_action(Primitive.TURN_R90, 0)
                        self._execute_primitive_action(Primitive.TURN_L90, 0)
                    else:
                        self._execute_primitive_action(Primitive.TURN_L90, 0)
                        self._execute_primitive_action(Primitive.TURN_R90, 0)
                    time.sleep(self.front_settle_s)

        self.get_logger().info(f"[{self.nav_mode}] primitive {action.primitive} x{action.count}")
        with self._lock:
            if nav.done or not self._running or self.navigator is not nav:
                return          # stopped/finished meanwhile: accept no further motion
        self._last_reason_code = None
        before_yaw = self._latest_yaw
        if action.primitive == Primitive.FWD_CELL:
            pre_front = self._pre_fwd_samples()
            # At-rest side ranges of THIS cell only: a bare 1.2 s window still held the previous cell's echoes, and
            # their median decided at random whether the side-post check could verify the move.
            pre_side = (self._recent_side_mm("L", since=self._last_done_t),
                        self._recent_side_mm("R", since=self._last_done_t))
        else:
            pre_front = []
            pre_side = None
        if nav.mode == NavMode.SCAN and action.primitive == Primitive.FWD_CELL and self._scan_fwd_contradicts_map(nav, pre_front):
            pre_mm = _stable_median(pre_front, self.travel_params) if pre_front else None
            if hasattr(nav, "on_fwd_refused"):
                nav.on_fwd_refused(pre_mm)
            self._latest_obs = None      # nothing moved: the next tick re-senses and re-decides on the demoted edge
            return
        is_turn = action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180)
        pending_heading_fix = None
        if is_turn:
            # At rest since the previous primitive only: a 1.2 s window still holds echoes from before/while the previous
            # turn when the brain decides quickly, and the post-turn heading check would compare against the wrong heading.
            since_t = self._last_done_t
            turn_pre = (self._recent_front_mm(since=since_t), self._recent_side_mm("L", since=since_t),
                        self._recent_side_mm("R", since=since_t))
        if nav.mode == NavMode.SCAN:
            ret = self._execute_primitive_detail(action.primitive, action.count, scan_motion=True)
        else:
            ret = self._execute_primitive_detail(action.primitive, action.count)
        success = ret[0]
        reason = ret[1] if len(ret) > 1 else ""
        ticks = ret[2] if len(ret) > 2 else getattr(self, "_last_done_ticks", 0)
        if is_turn:
            if success and ticks >= 30:
                self._last_turn_backoff_mm = float(ticks)
            else:
                self._last_turn_backoff_mm = 0.0
            time.sleep(self.front_settle_s)
            self._wait_fresh_front_sample(0.6)
            self._wait_fresh_side_sample(0.6)
            # Only readings since the turn ended: the 1.2 s window otherwise mixes in echoes taken while rotating.
            done_t = self._last_done_t
            turn_post = (self._recent_front_mm(since=done_t), self._recent_side_mm("L", since=done_t),
                         self._recent_side_mm("R", since=done_t))
            # sigma_fa: the pivot scrubs the chassis; the firmware's post-turn re-centre re-anchors it when it ran. A front
            # reading within 10 mm of the lattice after the turn proves the fore-aft offset is small -> anchored.
            # R34: the pivot always scrubs BOTH axes (a front anchor only fixes the fore-aft one) and a quarter turn swaps
            # them; the old code skipped the growth on a front anchor, so 'lateral 15 mm, certain' survived a scrub of
            # 100+ mm along the old heading (replay 1795426103 seed 551644: the robot ended in the next row).
            front_anchored = (turn_post[0] is not None
                              and classify_front_reading(turn_post[0], self.band_params) != FrontClass.DEAD
                              and abs(fold_offset_mm(turn_post[0], self.band_params)) <= 10.0 and turn_post[0] <= 600.0)
            sigma = self._fa.on_turn(action.primitive != Primitive.TURN_180, front_anchored=front_anchored)
            side_gap_mm = (self.cell_inner - float(getattr(self, "chassis_width", 0.15))) * 500.0
            pose = nav.pose
            # nav.commit() (below) has not applied the turn yet: judge the ranges against the POST-turn heading.
            post_heading = pose.heading
            if success:
                post_heading = {Primitive.TURN_L90: pose.heading.turn_left(), Primitive.TURN_R90: pose.heading.turn_right(),
                                Primitive.TURN_180: pose.heading.turn_180()}[action.primitive]
            left_wall = _side_belief(nav.map.get_wall_state(pose.r, pose.c, post_heading.turn_left()))
            right_wall = _side_belief(nav.map.get_wall_state(pose.r, pose.c, post_heading.turn_right()))
            side_check = centred_side_ranges(turn_post[1], turn_post[2], side_gap_mm, left_wall, right_wall)
            self._fa.on_side_echo(side_check is True)
            front_ok = (turn_post[0] is None or turn_post[0] > 600.0
                        or classify_front_reading(turn_post[0], self.band_params) == FrontClass.DEAD
                        or abs(fold_offset_mm(turn_post[0], self.band_params)) <= 40.0)
            # Uncertain only on POSITIVE contradicting evidence (a side/front range that disagrees with the map/lattice,
            # A2: L=298 mm against a mapped wall). Growing sigma alone is not evidence: with no near ranges the look
            # stays usable and the completion gate still demands two certain looks for any wall that seals R.
            # R34 (APPROVED-FIX site 5): the post-turn side ranges are LATERAL evidence as well.  Without a front echo to
            # anchor the turn, sigma_fa at/above fa_certain_max_sigma_mm keeps the pose uncertain whatever they say, and
            # the tick-level re-centre path runs for it (replay 1795815650 seed 944486: an unanchored TURN_180 at
            # sigma_fa 182 mm re-marked the pose certain, the next head-on look was written about the wrong cell).
            lateral_ok = not self._fa.lateral_untrusted
            fa_ok = self._fa_allows_certain()
            tight_pivot = any(s is not None and s < 60.0 for s in (turn_pre[1], turn_pre[2]))
            clean_fa_anchor = (
                success
                and front_anchored
                and not nav.pose_provisional
                and not (getattr(nav, "clamped_recentre_looks", 0) > 0)
                and not tight_pivot
            )
            withheld = False
            after = Pose(pose.r, pose.c, post_heading)       # the pose this certainty is about (committed below)
            if side_check is True:
                nav.pose_certain = front_ok and lateral_ok and fa_ok
                if front_ok and lateral_ok and not fa_ok:
                    withheld = True
                    self._withhold_certain(nav, "side ranges centred", after)
            elif side_check is False:
                nav.pose_certain = False
            else:
                if clean_fa_anchor:
                    nav.pose_certain = front_ok and lateral_ok and fa_ok
                    if front_ok and lateral_ok and not fa_ok:
                        withheld = True
                        self._withhold_certain(nav, "front anchored turn with inconclusive sides", after)
                else:
                    kept = nav.pose_certain and front_ok and lateral_ok
                    nav.pose_certain = kept and fa_ok
                    if kept and not fa_ok:
                        withheld = True
                        self._withhold_certain(nav, "side ranges inconclusive, previous state certain", after)
            if (side_check is True or side_check is None) and front_ok and not lateral_ok:
                self.get_logger().info(
                    f"[POSE] certain=False reason=lateral offset unverified (sigma_lat={self._fa.sigma_lat_mm:.0f} mm >= "
                    f"{self._fa.lateral_untrusted_sigma_mm:.0f} mm, no side echo near enough to measure it)")
            if tight_pivot:
                nav.pose_certain = False
                self.get_logger().warn(
                    "[POSE] certain=False reason=tight-wall pivot scrub hazard (< 60 mm)"
                )
            nav.sigma_fa = self._fa.sigma_mm
            nav.sigma_lat = self._fa.sigma_lat_mm
            if self.post_turn_close_front and turn_post[0] is not None and turn_post[0] < 60.0:
                nav.post_turn_close_front_looks = 2
                if getattr(nav, "scan", None) is not None:
                    nav.scan.post_turn_close_front_looks = 2
                self.get_logger().info(
                    f"[SCAN] post-turn front echo {turn_post[0]:.1f} mm < 60 mm: "
                    "next 2 head-on looks marked uncertain (broadened Addendum B)"
                )
            self.get_logger().info(
                f"[POSE] sigma_fa={sigma:.0f} mm sigma_lat={self._fa.sigma_lat_mm:.0f} mm "
                f"after {action.primitive.name}")
            self.get_logger().info(
                f"[POSE] certain={nav.pose_certain} reason="
                f"{'side/front ranges consistent or inconclusive' if nav.pose_certain else 'fore-aft sigma gate' if withheld else 'range/lattice mismatch'}")
            fmt = lambda v: f"{v:.1f} mm" if v is not None else "None"
            self.get_logger().info(
                f"[TURN DRIFT] {action.primitive.name}: "
                f"pre=[F={fmt(turn_pre[0])}, L={fmt(turn_pre[1])}, R={fmt(turn_pre[2])}] "
                f"post=[F={fmt(turn_post[0])}, L={fmt(turn_post[1])}, R={fmt(turn_post[2])}]"
            )
            if success and self.turn_heading_check_enabled:
                heading_check = check_heading_after_turn(
                    turn_pre, turn_post, quarter_turns_cw(action.primitive.name), post_heading,
                    maze_map=nav.map, cell=(pose.r, pose.c), params=self.heading_params)
                self.get_logger().info(
                    f"[HEADING CHECK] {action.primitive.name} -> believed {post_heading.label}: "
                    f"{heading_check.verdict} {heading_check.detail}")
                if heading_check.verdict == "MISMATCH":
                    pending_heading_fix = heading_check
        if reason == "SCAN_NOT_DISPATCHED":
            return
        if reason == "SCAN_CANCELLED" and action.primitive != Primitive.FWD_CELL:
            time.sleep(self.front_settle_s)
        # After ANY failed/aborted FWD (except link loss) the robot stands still: measure
        # the front ruler so the navigator can decide partial travel and gate wall evidence
        # on real geometry (fix 4: never assume 0 travel). The post reading alone still
        # reaches the navigator (map-band re-localisation) when the pre one is unusable.
        pre_med = post_med = None
        if (action.primitive == Primitive.FWD_CELL and not success
                and reason != "LINK_LOST"):
            post_front = self._post_fwd_samples()
            pre_med = _stable_median(pre_front, self.travel_params)
            post_med = _stable_median(post_front, self.travel_params)
            if pre_med is None and post_med is None:
                pre_med = post_med = None
            elif pre_med is not None and post_med is not None:
                t = pre_med - post_med
                self.get_logger().info(
                    f"failed-FWD ruler: pre={pre_med:.0f} mm post={post_med:.0f} mm "
                    f"travelled={t:.0f} mm")
                pitch = self.travel_params.pitch_mm
                frac = t / pitch
                margin = PARTIAL_TRAVEL_MARGIN_MM / pitch
                if -margin <= frac < 0.5 - margin:
                    self._expected_fore_aft_offset[(nav.pose.r, nav.pose.c, int(nav.pose.heading))] = t
            else:
                self.get_logger().info(
                    f"failed-FWD ruler incomplete: pre={pre_med} post={post_med} "
                    f"(map bands may still decide)")
        with self._lock:
            if nav.mode == NavMode.SCAN and (self.navigator is not nav or nav.done):
                return
            if nav.mode == NavMode.SCAN and self.stage == "SCAN_STOPPING" and not success and reason != "LINK_LOST":
                if reason != "SCAN_CANCELLED":
                    nav.pose_provisional = True
                    nav.fault_reason = "could not confirm scan stop: " + reason
                    nav.status = NavStatus.FAULT
                    self._finish_navigation(nav)
                else:
                    self._reconcile_scan_stop(nav, action, pre_med, post_med, before_yaw)
                return
            turn_f = turn_post[0] if (action.primitive in (Primitive.TURN_L90, Primitive.TURN_R90, Primitive.TURN_180) and 'turn_post' in locals()) else None
            nav.sigma_fa = self._fa.sigma_mm
            nav.sigma_lat = self._fa.sigma_lat_mm
            prev_pose = nav.pose
            is_travel_unverified = (
                not success and action.primitive == Primitive.FWD_CELL
                and (getattr(self, "_last_reason_code", None) == TRAVEL_UNVERIFIED_REASON
                     or "reason=7" in reason or "TRAVEL_UNVERIFIED" in reason)
            )
            deflected_deg = self._fwd_deflection_deg(before_yaw) if is_travel_unverified else None
            clean_reason7_full = (
                is_travel_unverified
                and nav.mode == NavMode.SCAN
                and action.count == 1
                and self.stage == "SCANNING"
                and reason not in ("LINK_LOST", "SCAN_CANCELLED", "SCAN_NOT_DISPATCHED",
                                   "TIMEOUT", "timeout sending goal", "goal rejected")
                and "DISARMED" not in reason
                and (deflected_deg is None or deflected_deg <= self.FWD_DEFLECTION_DEG)
                and not (pre_med is not None and post_med is not None
                         and (pre_med - post_med) < 0.5 * self.travel_params.pitch_mm)
            )
            nav.commit(action, success, reason=reason, link_lost=(reason == "LINK_LOST"),
                       reason_code=self._last_reason_code,
                       pre_front_mm=pre_med, post_front_mm=(post_med if action.primitive == Primitive.FWD_CELL else turn_f),
                       cell_pitch_mm=self.travel_params.pitch_mm,
                       full_move=clean_reason7_full)
            nav_advanced = (nav.pose != prev_pose)
            if pending_heading_fix is not None and not nav.done:
                self._apply_heading_correction(nav, pending_heading_fix)
            self._belief_pose = nav.pose
            if nav.done:
                self._finish_navigation(nav)
                return
        if not success and reason == "LINK_LOST":
            self._link_cut_motion = action.primitive != Primitive.HALT
            return  # FAULT already latched: never retry / re-sense while the link is down
        if not success:
            pose_note = "position estimated" if nav.pose_provisional else "rechecking position"
            self.get_logger().warn(f"primitive {action.primitive} failed ({reason}); {pose_note}, re-sensing")
            self._latest_obs = None
            self._execute_primitive_action(Primitive.HALT, 0)  # stop, then STOP -> DONE -> CELL_OBS
        if (success or (is_travel_unverified and nav_advanced)) and action.primitive == Primitive.FWD_CELL:
            end_mm = self._recent_front_mm(window_s=0.8)
            anchored = success and end_mm is not None and classify_front_reading(end_mm, self.band_params) == FrontClass.WALL
            sigma = self._fa.on_fwd(anchored)
            self.get_logger().info(f"[POSE] sigma_fa={sigma:.0f} mm after FWD ({'anchored on the end wall' if anchored else 'unanchored'})")
            if clean_reason7_full and nav_advanced:
                self.travel_unverified += 1
                self._why("TRAVEL_UNVERIFIED", "FULL_MOVE_ACCEPTED",
                          f"full interior FWD finished without front echo (reason 7): travel counted to "
                          f"({nav.pose.r},{nav.pose.c}), sigma_fa={sigma:.0f} mm grows until front anchor",
                          nav, decided_by="rule:travel_unverified")
            if anchored:
                nav.pose_certain = True
                if hasattr(nav, "mark_anchor"):
                    nav.mark_anchor()
            elif nav.mode == NavMode.SCAN:
                # Round-7 replay: an unanchored FWD kept a stale 'uncertain' into the next cell although L=89/R=99 mm
                # proved the chassis centred -> every look uncertain -> INCOMPLETE. Positive side evidence restores it;
                # a contradiction (False) clears it; inconclusive keeps the previous state.
                check = self._side_check_now(nav)
                fa_ok = self._fa_allows_certain()
                if check is True:
                    self._fa.on_side_echo(True)
                    if fa_ok:
                        nav.pose_certain = True
                    else:
                        # R34 (RCA 7.8): the side ranges prove the LATERAL axis only; with sigma_fa at/above the gate the
                        # cell index is unknown (944486: 139 mm unanchored, 164 mm off the row centre, a flank WALL
                        # written certain about the neighbouring cell), so the pose stays uncertain.
                        nav.pose_certain = False
                        self._withhold_certain(nav, "side ranges centred")
                elif check is False:
                    nav.pose_certain = False
                else:
                    kept = nav.pose_certain and not self._fa.lateral_untrusted
                    nav.pose_certain = kept and fa_ok
                    if kept and not fa_ok:
                        self._withhold_certain(nav, "side ranges inconclusive, previous state certain")
            self._recentre_attempts.clear()      # a new cell: re-centre attempts are per directed pose
            self._scan_recentre_tries = {}
            self._scan_recentre_cell = (nav.pose.r, nav.pose.c)
        if success and action.primitive == Primitive.FWD_CELL and not self._verify_after_fwd(nav, pre_front, action.count, pre_side=pre_side, before_yaw=before_yaw):
            return  # FAULT latched: no further autonomous motion
        nav.sigma_fa = self._fa.sigma_mm
        nav.sigma_lat = self._fa.sigma_lat_mm
        if nav.mode == NavMode.SCAN and self.stage != "SCANNING":
            return
        # fresh walls from the new cell (or re-sense after a failure); never plan blind
        if not self._resense():
            with self._lock:
                if not nav.done and (nav.mode != NavMode.SCAN or self.stage == "SCANNING"):
                    nav.fault_reason = "no CELL_OBS after primitive (sensor/link)"
                    nav.status = NavStatus.SCAN_INCOMPLETE if nav.mode == NavMode.SCAN else NavStatus.FAULT
                    self._finish_navigation(nav)

    def _reconcile_scan_stop(self, nav, action, pre_mm, post_mm, before_yaw):
        """Reconcile an intentional abort without recording observations."""
        pose = nav.pose
        confirmed = False
        if not nav.pose_provisional and action.primitive == Primitive.FWD_CELL:
            pitch = self.travel_params.pitch_mm
            tolerance = min(self._manual_invalidate_mm * 2, pitch / 4)
            band = nav._front_wall_band(pose, pitch, max(self.width, self.height) - 1)
            if band is None and pre_mm is not None and post_mm is not None:
                # No confidently known wall ahead (seed 559606 r12: 230 of 365 mm, far wall still UNKNOWN): the
                # ruler alone decides, exactly as Navigator._resolve_partial_travel does after a failed FWD.
                frac = (pre_mm - post_mm) / pitch
                margin = PARTIAL_TRAVEL_MARGIN_MM / pitch
                if -margin <= frac < 0.5 - margin:
                    confirmed = True
                    self._expected_fore_aft_offset[(pose.r, pose.c, int(pose.heading))] = pre_mm - post_mm
                elif 0.5 + margin < frac <= 1.0 + margin and self.maze_map.is_passable(pose.r, pose.c, pose.heading):
                    nav.tracker.set_pose(pose.forward())
                    confirmed = True
                self.get_logger().info(
                    f"scan-stop ruler (no front band): travelled {pre_mm - post_mm:.0f} mm = {frac:.2f} cells "
                    f"-> {'confirmed' if confirmed else 'ambiguous, Recover'}")
            elif band is not None and pre_mm is not None and post_mm is not None:
                source_mm = sum(band) / 2
                if abs(pre_mm - source_mm) <= tolerance:
                    if abs(post_mm - source_mm) <= tolerance:
                        confirmed = True
                        self._expected_fore_aft_offset[(pose.r, pose.c, int(pose.heading))] = pre_mm - post_mm
                    elif abs(post_mm - (source_mm - pitch)) <= tolerance and self.maze_map.is_passable(
                        pose.r, pose.c, pose.heading
                    ):
                        nav.tracker.set_pose(pose.forward())
                        confirmed = True
                    else:
                        # STOP mid-cell (seed 559606 r11: 309 of 365 mm, 58 mm short of the next centre). The source
                        # reading anchors the start, so the ruler decides the cell unless it is near the half-cell
                        # boundary (same margin as Navigator._resolve_partial_travel). Resume re-anchors on the next FWD.
                        frac = (pre_mm - post_mm) / pitch
                        margin = PARTIAL_TRAVEL_MARGIN_MM / pitch
                        if -margin <= frac < 0.5 - margin:
                            confirmed = True
                            self._expected_fore_aft_offset[(pose.r, pose.c, int(pose.heading))] = pre_mm - post_mm
                        elif 0.5 + margin < frac <= 1.0 + margin and self.maze_map.is_passable(
                            pose.r, pose.c, pose.heading
                        ):
                            nav.tracker.set_pose(pose.forward())
                            confirmed = True
        elif not nav.pose_provisional and before_yaw is not None:
            after_yaw = self._latest_yaw
            if after_yaw and 0 <= self._last_done_t - before_yaw[0] <= 5 and after_yaw[0] >= self._last_done_t - 0.08:
                angle = math.remainder(after_yaw[1] - before_yaw[1], 2 * math.pi)
                quarter_turns = round(angle / (math.pi / 2))
                if abs(angle - quarter_turns * math.pi / 2) <= math.radians(8):
                    heading = Direction((int(pose.heading) - quarter_turns) % 4)
                    nav.tracker.set_pose(Pose(pose.r, pose.c, heading))
                    confirmed = True
        nav.pose_provisional = not confirmed
        self._belief_pose = nav.pose
        if not confirmed:
            self._scan_pose_needs_realign = True
            self._scan_reason = "Scan paused with uncertain position. Place the car again before resuming."

    def _finish_scan_pause(self):
        """Called by the worker after the active primitive and verification return."""
        nav = self.navigator
        if nav is None:
            return
        if self._fw_state != "ARMED":
            nav.status = NavStatus.FAULT
            nav.fault_reason = "robot left ARMED before Scan stop was confirmed"
            self._finish_navigation(nav)
            return
        if self._scan_pose_needs_realign and nav.mode == NavMode.SCAN:
            try:
                pose = self._relocalise_scan_pose()
                self._belief_pose = pose
                nav.tracker.set_pose(pose)
                front_mm = self._recent_front_mm()
                if front_mm is not None and abs(fold_offset_mm(front_mm, self.band_params)) > self.recentre_max_offset_mm:
                    nav.pose_provisional = True
                    self.get_logger().warn(
                        f"SCAN pause re-localisation: front {front_mm:.0f} mm implies offset {fold_offset_mm(front_mm, self.band_params):+.0f} mm > {self.recentre_max_offset_mm:.0f} mm "
                        f"(firmware RECENTER_MAX_MOVE_MM=120); keeping provisional"
                    )
                else:
                    nav.pose_provisional = False
                    self._scan_pose_needs_realign = False
                    self._scan_reason = ""
            except Exception as e:
                self.get_logger().warn(f"SCAN pause re-localisation failed: {e}")
        self._belief_pose = nav.pose
        self._manual_pose_rebase(nav.pose, keep_invalid=nav.pose_provisional or self._manual_during_autonomy)
        self._latest_obs = None
        self.stage = "SCAN_PAUSED"

    def _finish_navigation(self, nav: Navigator):
        """Caller holds self._lock. Map the navigator outcome to the published stage."""
        self._belief_pose = nav.pose
        if nav.pose_provisional and (nav.mode == NavMode.SCAN or nav.known_only):
            self._scan_pose_needs_realign = True
        # The navigator's final pose is trusted (unless a manual takeover perturbed the run).
        self._manual_pose_rebase(
            nav.pose, keep_invalid=self._manual_during_autonomy or nav.pose_provisional)
        self._running = False
        self._stop_pending = True    # any terminal stage: send STOP, accept no further motion
        if nav.status == NavStatus.ESCAPED:
            self.stage = "ESCAPED"
        elif nav.status == NavStatus.ARRIVED:
            self.stage = "COMPLETED" if self.nav_mode == "MICROMOUSE" else "ARRIVED"
        elif nav.status in (NavStatus.SCAN_COMPLETE, NavStatus.SCAN_INCOMPLETE):
            self.stage = nav.status.value
            self._scan_reason = nav.fault_reason
        elif (self.auto_resume and "link lost" in (nav.fault_reason or "") and self._fw_state != "FAULT_ESTOP"
              and self._last_start is not None):
            self._resume_request = self._last_start
            self.stage = "RECONNECTING"
            self.fault_reason = "connection lost: the run continues by itself when the car is back"
            if self._link_cut_motion:
                self._manual_pose_rebase(nav.pose, keep_invalid=True)   # the cut move: re-check the cell by sonar
        else:
            self.stage = "FAULT"
            self.fault_reason = nav.fault_reason or {
                NavStatus.NO_EXIT: "no exit found: every border edge is a wall",
                NavStatus.UNREACHABLE: "goal unreachable with known walls",
                NavStatus.LOST: "pose lost: observations contradict the map",
            }.get(nav.status, str(nav.status))
        self.get_logger().info(f"Navigation finished: {nav.status} -> stage {self.stage} {self.fault_reason}")
        self._record_run_end(nav)

    def _record_run_end(self, nav: Navigator) -> None:
        """Caller holds self._lock. Why the run ended (WHY-FEED-INTEGRATION sites 9 and 10): the outcome, the
        reason with the measurements the fault was latched on, the exit confirmation when there was one, the
        final scan progress. Once per navigator."""
        if getattr(nav, "_run_end_recorded", False):
            return
        nav._run_end_recorded = True
        try:
            status = nav.status
            reason = getattr(nav, "fault_detail", None) or nav.fault_reason
            decided_by = {
                NavStatus.SCAN_COMPLETE: "rule:scan_explorer.completion_gate",
                NavStatus.ESCAPED: "rule:escape.confirm_exit",
                NavStatus.ARRIVED: "rule:navigator.arrival",
            }.get(status, "rule:fail_safe")
            extra = None
            if status == NavStatus.ESCAPED:
                reason = (f"outside confirmed by the side sonars: {nav._conf_ok} confirming look(s), "
                          f"{nav._conf_bad} contradicting, {nav._conf_tries} in total")
            elif status == NavStatus.ARRIVED:
                cells = ", ".join(f"({r},{c})" for r, c in sorted(nav.goal_cells)) or "the goal"
                reason = f"arrived: the observations match the map at the target {cells}"
            elif status == NavStatus.SCAN_COMPLETE:
                if getattr(nav.scan, "partial_complete", False):
                    reason = nav.fault_reason or "survey complete with unresolved edges left UNKNOWN"
                else:
                    reason = "scan complete: every reachable cell is surveyed and every sealing wall is confirmed"
            if nav.mode == NavMode.SCAN and getattr(nav, "scan", None) is not None:
                progress = nav.scan.progress()
                extra = {"progress": {"coverage_pct": progress.get("coverage_pct"),
                                      "frontier_count": progress.get("frontier_count")}}
                if status == NavStatus.SCAN_COMPLETE:
                    reason += f" (coverage {progress.get('coverage_pct')}%)"
            self._record_decision(status.name, "RUN_ENDED", reason or f"{status} -> {self.stage}", nav.pose,
                                  extra=extra, mode=nav.mode.value, decided_by=decided_by,
                                  pose_certain=self._manual_pose_valid, pose_provisional=nav.pose_provisional,
                                  maze_map=nav.map)
        except Exception as exc:  # noqa: BLE001 - a record must never stop the run from ending
            self._why_warn("RUN_ENDED", exc)

    def _autonomy_loop(self):
        """Single autonomy loop: every mode (ESCAPE / A_TO_B / micromouse explore) is a Navigator."""
        while rclpy.ok() and not self._closed:
            with self._lock:
                if self.stage == "SCAN_STOPPING":
                    self._finish_scan_pause()
            if self._stop_pending:
                self._stop_pending = False
                self._execute_primitive_action(Primitive.HALT, 0)
            if not self._running:
                time.sleep(0.1)
                continue
            if self.stage in ("ESCAPING", "NAVIGATING", "EXPLORING", "SCANNING"):
                try:
                    self._navigation_tick()
                except Exception as exc:  # noqa: BLE001 - the loop must survive: an escaped error used to kill it
                    self._autonomy_tick_failed(exc)
            else:
                time.sleep(0.1)

    def _arbitrate_look_heading(self, obs: CellObservation) -> None:
        """Sensor roles: the gyro turns the car, the ultrasonics position it. When the gyro's cardinal for this look
        disagrees with the believed heading, the at-rest ranges decide against this cell's confirmed map edges
        (core.heading_check.arbitrate_gyro_heading). If they reject the gyro's cardinal, keep the belief and re-anchor
        the firmware-to-maze frame so later looks agree; otherwise the gyro's measured rotation stands (as before)."""
        nav = self.navigator
        if (not self.turn_heading_check_enabled or nav is None or not self.use_absolute_heading
                or obs.heading is None or self.arm_heading_reference is None):
            return
        pose = nav.pose
        if obs.heading == pose.heading or not nav.map.is_inside(pose.r, pose.c):
            return
        left, right = obs.side_mm if obs.side_mm else (None, None)
        front = obs.front_state[1] if obs.front_state and obs.front_state[0] == "echo" else None
        result = arbitrate_gyro_heading((front, left, right), pose.heading, obs.heading, nav.map, (pose.r, pose.c),
                                        params=self.heading_params)
        self.get_logger().info(f"[HEADING ARBITER] {result.detail}")
        if not result.sonar_overrode_gyro:
            return
        shift = (int(result.heading) - int(obs.heading)) % 4
        self.arm_heading_reference = Direction((int(self.arm_heading_reference) + shift) % 4)
        obs.heading = result.heading
        self.heading_corrections += 1
        self.get_logger().warn(f"[HEADING ARBITER] gyro frame re-anchored by sonar: {result.detail}")
        self._why("HEADING_CHECK", "GYRO_REJECTED",
                  f"the gyro reported a different cardinal but the ultrasonic ranges confirm "
                  f"{result.heading.label}: {result.detail}", nav, decided_by="rule:sonar_heading_arbiter")

    def _state_snapshot_locked(self) -> dict:
        pose = self.navigator.pose if (self.navigator is not None and self._running) else self._belief_pose
        mission = None
        if self._resume_request is not None:
            mission = {"mode": self._resume_request[0], "goals": self._resume_request[1]}
        elif self._running and self._last_start is not None:
            mission = {"mode": self._last_start[0], "goals": self._last_start[1]}
        return {
            "geometry": self.geometry.to_dict(),
            "pose": {"r": int(pose.r), "c": int(pose.c), "h": int(pose.heading)},
            "arm_ref": int(self.arm_heading_reference),
            "mission": mission,
        }

    def _save_state_now(self) -> None:
        """Write the durable state if it changed. Never raises: a full disk must not stop the robot."""
        if not self.state_file:
            return
        with self._lock:
            snap = self._state_snapshot_locked()
        if snap == self._last_saved_snapshot:
            return
        try:
            save_state(self.state_file, dict(snap, saved_at=time.time()))
            self._last_saved_snapshot = snap
        except OSError as exc:
            self.get_logger().warn(f"[STATE] could not save {self.state_file}: {exc}")

    def _state_tick(self) -> None:
        """2 Hz: save the position/mission, and continue a run that a link loss interrupted (auto_resume)."""
        self._save_state_now()
        if not self.auto_resume:
            return
        call_arm = False
        with self._lock:
            req = self._resume_request
            if req is None or self._running:
                return
            st = self._fw_state
            if st == "FAULT_ESTOP":
                self._resume_request = None
                self.stage, self.fault_reason = "FAULT", "E-STOP: the run does not continue by itself; press Start"
                return
            fresh = self._robot_state_topic_t is not None and time.monotonic() - self._robot_state_topic_t < 1.0
            if not fresh:
                return
            if st == "ARMED":
                mode, goals = req
                self._resume_request = None
                try:
                    msg = self._start_navigation(mode, [tuple(g) if isinstance(g, list) else g for g in goals])
                except ValueError as exc:
                    self.stage, self.fault_reason = "FAULT", f"could not continue the run after reconnecting: {exc}"
                    self.get_logger().error(f"[RESUME] {self.fault_reason}")
                    return
                self._link_cut_motion = False
                self.resumes += 1
                self.get_logger().warn(f"[RESUME] car is back: {msg}")
                self._note_owner("RESUMED", f"connection restored: {msg}")
                return
            if st in ("FAULT_LINK", "DISARMED") and time.monotonic() - self._resume_arm_t >= self.auto_resume_arm_retry_s:
                self._resume_arm_t = time.monotonic()
                call_arm = True
        if call_arm and self.arm_client.service_is_ready():
            self.get_logger().warn(f"[RESUME] car reconnected ({st}): arming to continue the run")
            self.arm_client.call_async(Trigger.Request())

    def _apply_heading_correction(self, nav, check) -> None:
        """Caller holds self._lock, after nav.commit() of the turn. The sonar ranges showed the car faces
        ``check.offset`` quarter turns (clockwise) away from the heading the gyro reported. Rotate the belief AND the
        firmware-to-maze frame (arm_heading_reference), so later CELL_OBS headings - which the navigator trusts
        (use_absolute_heading) - agree with the corrected heading instead of undoing it. Position is unchanged; the
        pose is marked uncertain so the next look re-verifies it."""
        old = nav.pose
        new_heading = Direction((int(old.heading) + check.offset) % 4)
        nav.tracker.set_pose(Pose(old.r, old.c, new_heading))
        self.arm_heading_reference = Direction((int(self.arm_heading_reference) + check.offset) % 4)
        nav.pose_certain = False
        self.heading_corrections += 1
        reason = (f"after the turn the sonar ranges contradict the gyro heading {old.heading.label}: the car faces "
                  f"{new_heading.label} ({check.detail}); heading and frame corrected, pose re-verified at the next look")
        self.get_logger().warn(f"[HEADING CHECK] corrected {old.heading.label} -> {new_heading.label}: {check.detail}")
        self._why("HEADING_CHECK", "CORRECTED", reason, nav, decided_by="rule:turn_heading_check")

    AUTONOMY_ERROR_REASON = "autonomy error: run stopped safely (see brain log)"

    def _autonomy_tick_failed(self, exc: BaseException) -> None:
        """An unexpected error in a navigation tick ends the run as a visible FAULT and stops the car.

        Before this, the exception killed the autonomy thread: the stage stayed ESCAPING/SCANNING and every later
        Start was accepted but never executed. Fail closed: STOP is queued, the run is final, nothing re-arms."""
        import traceback
        detail = f"{type(exc).__name__}: {exc}"
        self.get_logger().error(f"{self.AUTONOMY_ERROR_REASON}: {detail}\n{traceback.format_exc()}")
        with self._lock:
            nav = self.navigator
            try:
                if nav is not None and not nav.done:
                    nav.fault_reason = self.AUTONOMY_ERROR_REASON
                    nav.fault_detail = detail
                    nav.status = NavStatus.FAULT
                    self._finish_navigation(nav)
                    return
            except Exception as inner:  # noqa: BLE001 - fall through to the minimal latch below
                self.get_logger().error(f"finishing the failed run also failed: {type(inner).__name__}: {inner}")
            self._running = False
            self._stop_pending = True
            self.stage = "FAULT"
            self.fault_reason = self.AUTONOMY_ERROR_REASON

    def _record_decision(self, outcome, action, reason, pose, extra=None, **evidence):
        """Append one explanation to the decision ring and, beside it, one structured WhyRecord.

        The entry keeps the text fields the web "Why?" panel and the agent's get_decisions read (seq, t_ms,
        outcome, action, reason, why, pose) and carries the record under ``evidence``: the pose and how far it
        is trusted, the four map edges with the one the action is about, the sonar readings, the rule that
        decided, the Markov belief masses and the alternatives while there are any.

        ``evidence`` keyword arguments: mode, decided_by, confidence, goal, pose_certain, pose_provisional,
        belief, maze_map, obs (a CellObservation: its readings), acoustic (an AcousticEvidence), alternatives,
        semantic_part. ``extra`` adds plain keys to the entry itself.

        Logging only: no primitive, no I/O, and nothing reads a record back. The caller holds self._lock (the
        navigation tick, a service handler) or is the autonomy thread between two primitives; the ring itself
        is guarded by _decision_lock. Evidence that cannot be read is left out: a record must never stop the
        loop that decided."""
        primitive = getattr(action, "primitive", action)
        action_name = getattr(primitive, "name", str(primitive))
        outcome_name = getattr(outcome, "value", getattr(outcome, "name", str(outcome)))
        edge_why = ""
        direction = None
        if action_name == "TURN_L90":
            direction = pose.heading.turn_left()
            verb = "turning left"
        elif action_name == "TURN_R90":
            direction = pose.heading.turn_right()
            verb = "turning right"
        elif action_name == "TURN_180":
            direction = pose.heading.turn_180()
            verb = "turning around"
        elif action_name.startswith("FWD_CELL"):
            direction = pose.heading
            verb = "moving forward"
        else:
            verb = action_name.lower().replace("_", " ")
        if direction is not None:
            try:
                edge_state = self.maze_map.get_wall_state(pose.r, pose.c, direction)
                if edge_state == WallState.UNKNOWN:
                    edge_why = f"{direction.name.lower()} edge still unknown, needs a head-on look"
                elif edge_state == WallState.WALL:
                    edge_why = f"{direction.name.lower()} edge is a wall"
                else:
                    edge_why = f"{direction.name.lower()} edge is open"
            except (AttributeError, IndexError, ValueError):
                edge_why = ""
        reason_text = str(reason or "").strip()
        why_parts = [part for part in (f"{verb}: {edge_why}" if edge_why else verb, reason_text) if part]
        why = "; ".join(why_parts)[:240]
        with getattr(self, "_decision_lock", nullcontext()):
            self._decision_seq += 1
            entry = {
                "seq": self._decision_seq,
                "t_ms": int(time.time() * 1000),
                "outcome": str(outcome_name),
                "action": str(action_name),
                "reason": reason_text,
                "why": why,
                "pose": {"r": int(pose.r), "c": int(pose.c), "h": int(pose.heading)},
            }
            if extra:
                entry.update(extra)
            feed = getattr(self, "_why_feed", None)
            if feed is not None:
                record = self._why_record(feed, action, outcome, reason_text, pose, evidence, self._decision_seq)
                if record is not None:
                    entry["evidence"] = record
            self._decision_log.append(entry)
            del self._decision_log[:-8]
        return entry

    def _why_record(self, feed, action, outcome, reason, pose, evidence, seq):
        """The structured record of one decision (the ring entry's ``evidence``). None, and one warning per
        error type, when it cannot be built: the text entry is then published on its own."""
        try:
            maze_map = evidence.get("maze_map") or getattr(self, "maze_map", None)
            part = evidence.get("semantic_part")
            if part is None and maze_map is not None and maze_map.is_inside(pose.r, pose.c):
                part = semantic_part_of(self._parts_locked()[0], pose.r, pose.c)
            acoustic = evidence.get("acoustic") or acoustic_evidence(evidence.get("obs"))
            return feed.record(
                action, outcome=outcome, mode=evidence.get("mode") or getattr(self, "nav_mode", ""),
                rationale=reason, decided_by=evidence.get("decided_by", ""), confidence=evidence.get("confidence"),
                step=seq, goal=evidence.get("goal"), pose=pose,
                pose_certain=evidence.get("pose_certain"), pose_provisional=evidence.get("pose_provisional"),
                belief=evidence.get("belief"),
                map_evidence=map_evidence(maze_map, pose, action, part),
                acoustic=acoustic if isinstance(acoustic, AcousticEvidence) else acoustic_evidence(None),
                alternatives=evidence.get("alternatives") or (),
            ).to_dict()
        except Exception as exc:  # noqa: BLE001 - logging must never stop the loop that decided
            self._why_warn(action, exc)
            return None

    def _note_locked(self, outcome, action, reason, pose, **evidence) -> None:
        """Caller holds self._lock. One record that must never change the answer of the handler writing it
        (a mode start, a realign): a failure is logged and the handler goes on."""
        try:
            self._record_decision(outcome, action, reason, pose, **evidence)
        except Exception as exc:  # noqa: BLE001
            self._why_warn(action, exc)

    def _why_warn(self, action, exc) -> None:
        """One warning per error type: the why-feed must not flood the log when it is ill."""
        kind = type(exc).__name__
        if kind not in self.__dict__.setdefault("_why_warned", set()):
            self._why_warned.add(kind)
            self.get_logger().warn(f"why-feed: evidence of '{action}' not recorded ({kind}: {exc})")

    def _why(self, action, outcome, reason, nav, pose=None, **extra):
        """One decision record about ``nav``: its pose, how far it is trusted and its map are the evidence.
        Called by the autonomy thread between two primitives (no lock held) or under self._lock; never raises."""
        try:
            self._record_decision(outcome, action, reason, pose or nav.pose, pose_certain=nav.pose_certain,
                                  pose_provisional=nav.pose_provisional, maze_map=nav.map, **extra)
        except Exception as exc:  # noqa: BLE001 - a record must never stop the loop that decided
            self._why_warn(action, exc)

    def _pose_trust(self) -> Tuple[Pose, bool, bool]:
        """The pose /maze/state shows, whether it is trusted, and whether its cell is inside the maze."""
        nav = self.navigator
        pose = nav.pose if nav is not None else self._belief_pose
        provisional = nav is not None and nav.pose_provisional
        return pose, self._manual_pose_valid and not provisional, self.maze_map.is_inside(pose.r, pose.c)

    def _parts_locked(self):
        """(label_parts analysis, describe() output) of the map around the robot, Smart Core V2 L2b.

        Read-only on the map. Recomputed only when an edge state, the robot's cell or the pose trust changed
        (about 6 ms on 16x16, nothing otherwise), so the telemetry timer and every decision record can ask.
        Without a trusted pose nothing is called reachable: the labels are still true, the reachability is not
        guessed."""
        maze_map = self.maze_map
        pose, trusted, inside = self._pose_trust()
        key = (_edge_fingerprint(maze_map), (pose.r, pose.c) if trusted and inside else None)
        cache = self._parts_cache
        if cache is None or cache[0] != key:
            analysis = maze_parts.label_parts(maze_map, key[1])
            description = maze_parts.describe(maze_map, {
                "row": pose.r, "col": pose.c, "heading": int(pose.heading),
                "pose_known": trusted, "inside_maze": inside,
            })
            cache = self._parts_cache = (key, analysis, description)
        return cache[1], cache[2]

    # -- why-feed call sites (Smart Core V2 L4): logging only, no site branches on a record ----------------
    def _nearest_frontier(self, nav) -> Optional[int]:
        """Travel distance, in cells, from the robot's cell to the nearest frontier (a cell with an unobserved
        edge) through confirmed openings. None when the explorer has no frontier left."""
        scan = getattr(nav, "scan", None)
        if scan is None:
            return None
        frontiers = scan._frontiers(scan._reachable())
        if not frontiers:
            return None
        distance = flood_fill(nav.map, {(nav.pose.r, nav.pose.c)}, treat_unknown_as_open=False)
        return min((distance[cell] for cell in frontiers if distance.get(cell, INF) < INF), default=None)

    def _record_step_decision(self, nav, action, obs, edge_lines) -> None:
        """Caller holds self._lock, right after nav.step(). One record per navigation step, in every mode.

        In SCAN the explorer observes and decides inside that one step() call: the edges the look just set
        are the evidence of the action chosen, so they go into the same record (WHY-FEED-INTEGRATION sites
        1-3). ``alternatives`` stays empty on purpose: the rule goes to the nearest frontier and considers
        no other, and listing frontiers as 'considered' would overstate it (the L3 frontier heuristic is NO-GO)."""
        try:
            pose = nav.pose
            here = (pose.r, pose.c)
            target = action_direction(action, pose.heading)
            target_state = (nav.map.get_wall_state(pose.r, pose.c, target)
                            if target is not None and nav.map.is_inside(*here) else None)
            name = getattr(getattr(action, "primitive", action), "name", str(action))
            goal, extra, reason = None, None, ""
            if nav.mode == NavMode.SCAN:
                decision = getattr(nav, "last_scan_decision", None)
                outcome = decision.outcome if decision is not None else "MOVE"
                reason = getattr(decision, "reason", "") or ""
                if str(outcome) in ("COMPLETE", "INCOMPLETE"):
                    decided_by = "rule:scan_explorer.completion_gate"
                elif name == "HALT" or (name.startswith("TURN") and target_state == WallState.UNKNOWN):
                    decided_by = "rule:scan_explorer.look_tour"       # a head-on look at an unobserved edge
                else:
                    decided_by = "rule:scan_explorer.nearest_frontier"
                    nearest = self._nearest_frontier(nav)
                    if nearest is not None:
                        reason = "; ".join(p for p in (reason, f"nearest unexplored cell {nearest} cell(s) away") if p)
                if edge_lines:
                    reason = "; ".join(p for p in (f"look set {', '.join(edge_lines[:3])}", reason) if p)
                if getattr(nav, "scan", None) is not None:
                    progress = nav.scan.progress()
                    extra = {"progress": {"coverage_pct": progress.get("coverage_pct"),
                                          "frontier_count": progress.get("frontier_count")}}
            else:
                if nav.status == NavStatus.EXITING:
                    outcome = "EXITING"
                elif nav.status == NavStatus.CONFIRMING_EXIT:
                    outcome = "CONFIRMING_EXIT"
                else:
                    outcome = "MOVE"
                if nav.status in (NavStatus.EXITING, NavStatus.CONFIRMING_EXIT):
                    decided_by = "rule:escape.exit_through_gap"
                    if nav.exit_edge is not None:
                        goal = {"r": nav.exit_edge[0], "c": nav.exit_edge[1], "reason": f"exit gap on the {nav.exit_edge[2].label} side"}
                elif nav.pose_provisional:
                    decided_by = "rule:navigator.provisional_step"
                    reason = "pose provisional: moving on the sonar reading alone, not on map cells"
                else:
                    decided_by = "rule:navigator.flood_fill_gradient"
                    if nav.mode == NavMode.A_TO_B:
                        cells = sorted(nav.goal_cells)
                        distance = flood_fill(nav.map, set(cells), treat_unknown_as_open=not nav.known_only).get(here)
                        away = f"{distance} cell(s) away" if distance is not None and distance < INF else "route not confirmed yet"
                        if len(cells) == 1:
                            goal = {"r": cells[0][0], "c": cells[0][1], "reason": f"target cell, {away}"}
                        else:
                            reason = f"target {away}"
                seen = getattr(nav, "_replans_seen", 0)
                if nav.replans > seen:
                    reason = "; ".join(p for p in ("replanned: the next cell changed after new walls", reason) if p)
                nav._replans_seen = nav.replans
            self._record_decision(outcome, action, reason, pose, extra=extra, mode=nav.mode.value, decided_by=decided_by,
                                  goal=goal, pose_certain=nav.pose_certain, pose_provisional=nav.pose_provisional,
                                  maze_map=nav.map, obs=obs)
        except Exception as exc:  # noqa: BLE001 - a record must never stop the loop that decided
            self._why_warn(action, exc)

    def _record_edge_trust(self, nav, edge_lines) -> None:
        """Caller holds self._lock, right after nav.step(). Log trust transitions from ScanExplorer.edge_log."""
        for line in edge_lines:
            if "demoted to UNKNOWN by the completion gate" in line:
                try:
                    self._why("EDGE_DEMOTED", "COMPLETION_GATE",
                              f"{line}: a wall with fewer than two certain-pose looks is not trusted to seal the "
                              f"scanned region, it is looked at again", nav, decided_by="rule:completion_gate")
                except Exception as exc:  # noqa: BLE001
                    self._why_warn("EDGE_DEMOTED", exc)
            elif "via border_exit_certain_pose" in line:
                try:
                    self._why("EDGE_OPEN", "BORDER_EXIT",
                              f"{line}: border edge resolved OPEN from a certain pose with clean no-echo looks",
                              nav, decided_by="rule:border_exit_certain_pose")
                except Exception as exc:  # noqa: BLE001
                    self._why_warn("EDGE_OPEN", exc)
            elif "withheld/UNRESOLVED: border_exit_certain_pose" in line:
                try:
                    self._why("EDGE_UNRESOLVED", "WITHHELD",
                              f"{line}: second border blind candidate withheld under per-scan limit (1/scan)",
                              nav, decided_by="rule:border_exit_certain_pose")
                except Exception as exc:  # noqa: BLE001
                    self._why_warn("EDGE_UNRESOLVED", exc)

    def _record_markov_events(self, nav) -> None:
        """Caller holds self._lock, right after nav.step(). The navigator's Markov events since the previous
        step, each as one record (WHY-FEED-INTEGRATION sites 4-6)."""
        events, nav.why_events = list(getattr(nav, "why_events", ())), []   # drain, then record
        for event in events:
            kind = event.get("event")
            try:
                if kind == "MARKOV_RESOLVED":
                    p1, p2 = event["belief"]
                    moved = tuple(event["from"])[:2] != tuple(event["to"])[:2] or event["from"][2] != event["to"][2]
                    self._why(
                        "MARKOV_RESOLVED", "POSE_CORRECTED" if moved else "POSE_CONFIRMED",
                        f"Markov recovery resolved the pose after {event['steps']} step(s): belief {p1:.2f}, second "
                        f"candidate {p2:.2f} (ratio {event['ratio']:.1f}); {event['demoted_edges']} edge(s) demoted since "
                        f"the last anchor", nav, decided_by="rule:markov_grid_resolver", mode=nav.mode.value,
                        belief=event["belief"], confidence=p1)
                elif kind == "MARKOV_STEP":
                    p1, p2 = event["belief"]
                    best = event["best"]
                    self._why(
                        event["action"], "DISAMBIGUATE",
                        f"Markov recovery step {event['step']} of {event['of']}: tell the cell hypotheses apart "
                        f"(best ({best[0]},{best[1]}) facing {best[2]}, belief {p1:.2f}, second {p2:.2f})", nav,
                        decided_by="rule:markov_disambiguation", mode=nav.mode.value, belief=event["belief"],
                        confidence=p1, goal={"r": best[0], "c": best[1], "reason": "best cell hypothesis"})
                elif kind == "MARKOV_GAVE_UP":
                    p1, p2 = event["belief"]
                    best = event["best"]
                    reason = event.get("reason") or (
                        f"Markov recovery used its {event['steps']} step(s): the belief is still the best candidate "
                        f"({best[0]},{best[1]}) facing {best[2]}, belief {p1:.2f}, second {p2:.2f}"
                        + ("" if event["contradicted"] else ", nothing contradicts it")
                        + "; continuing provisional until the next front anchor")
                    self._why("MARKOV_GAVE_UP", event["outcome"], reason, nav, decided_by="rule:markov_disambiguation",
                              mode=nav.mode.value, belief=event["belief"], confidence=p1)
            except Exception as exc:  # noqa: BLE001
                self._why_warn(kind, exc)

    def _release_navigator_pose(self) -> None:
        """Caller holds self._lock. The Navigator stops here and its pose becomes the manual-mode belief.

        Trusted only if it still was. A pose that manual driving already invalidated after the run ended,
        that a run left provisional, or that a STILL-RUNNING motion primitive may cut mid-cell (R32 BUG-2:
        the teardown used to re-trust the pose before the in-flight move's verdict landed) must stay
        untrusted: 'switch to manual' and /maze/stop used to re-trust it and to throw the manual
        dead-reckon away (2026-11-23, AI-agent step (b) open risk 6), so the Recover panel prefilled a
        stale cell and the next run planned from it."""
        if self.navigator is None:
            return
        if not self._manual_pose_valid:
            return                 # already untrusted: keep the belief and the dead-reckon since the last trusted pose
        move_may_be_cut = self._motion_active and self._motion_prim != Primitive.HALT
        self._belief_pose = self.navigator.pose
        self._manual_pose_rebase(self._belief_pose,
                                 keep_invalid=self._manual_during_autonomy or self.navigator.pose_provisional
                                 or move_may_be_cut)

    def _mode_state_fields(self) -> dict:
        """Additive /maze/state fields: mode, goal, live pose/heading, fault reason, maze geometry."""
        p = self.navigator.pose if self.navigator is not None else self._belief_pose
        inside = self.maze_map.is_inside(p.r, p.c)
        # With the Navigator dropped (a stop/manual switch tore the mode down) the pose is provisional
        # exactly when the belief is untrusted (R32 BUG-2: this used to read flat False after a
        # teardown, so 'switch to manual' looked like it re-trusted a provisional pose).
        provisional = (self.navigator.pose_provisional if self.navigator is not None
                       else not self._manual_pose_valid)
        exit_edge = self.navigator.exit_edge if self.navigator is not None else None
        if exit_edge is None and self.scan is not None:
            exit_edge = next(iter(self.scan.exits()), None)
        return {
            "mode": self.nav_mode,
            "goal": ({"row": self.nav_goal[0], "col": self.nav_goal[1]} if self.nav_goal else None),
            "pose": {
                "row": p.r, "col": p.c,
                "heading": int(p.heading), "heading_label": p.heading.label,
                "x": round((p.c + 0.5) * self.cell_pitch, 3),
                "y": round((p.r + 0.5) * self.cell_pitch, 3),
                "theta": round(math.pi / 2 - int(p.heading) * math.pi / 2, 4),
                "inside_maze": inside and self.stage != "ESCAPED",
                "pose_provisional": provisional,
                "pose_known": self._manual_pose_valid and not provisional,
            },
            "fault_reason": self.fault_reason,
            # False after manual driving invalidated the belief: the Recover/Place panel
            # must NOT prefill a stale cell (owner complaint 2026-11-18).
            "pose_known": self._manual_pose_valid and not provisional,
            "travel_corrections": self.travel_corrections,
            "heading_corrections": self.heading_corrections,
            "travel_unverified": self.travel_unverified,
            "front_check_failures": self.front_check_failures,
            "graze_downgrades": self.graze_downgrades,
            "partial_travel": (dict(self.navigator.partial_travel)
                               if self.navigator is not None else None),
            "realign_count": self.realign_count,
            "resumes": self.resumes,
            "heading_frame_valid": self._heading_frame_valid,
            "exit": ({"row": exit_edge[0], "col": exit_edge[1], "side": exit_edge[2].label}
                     if exit_edge else None),
            "scan": ({**self.scan.progress(), "reason": self._scan_reason or None}
                     if self.scan is not None else None),
            "scan_path": ([{"row": r, "col": c} for r, c in self._scan_path]
                          if self.nav_mode == "A_TO_B" and self._scan_path is not None else None),
            "maze": {"rows": self.height, "cols": self.width, "cell_size_m": self.cell_inner,
                     "cell_pitch_m": self.cell_pitch},
        }

    def _publish_telemetry_state(self):
        """Publishes /map, /maze/markers, and /maze/state."""
        with self._lock:
            # 1. /map: OccupancyGrid
            og_dict = export_occupancy_grid(self.maze_map, resolution=self.cell_pitch / 7.0, cell_size_m=self.cell_pitch)
            og = OccupancyGrid()
            og.header.stamp = self.get_clock().now().to_msg()
            og.header.frame_id = "map"
            og.info.resolution = og_dict["resolution"]
            og.info.width = og_dict["width"]
            og.info.height = og_dict["height"]
            og.info.origin.position.x = og_dict["origin"]["x"]
            og.info.origin.position.y = og_dict["origin"]["y"]
            og.data = og_dict["data"]
            self.pub_map.publish(og)

            # 2. /maze/state: JSON String (MazeStateUpdate schema compatible)
            ms_dict = export_maze_state_update(self.explorer, algorithm="MICROMOUSE")
            ms_dict["stage"] = self.stage
            ms_dict["state"] = self.stage
            ms_dict.update(self._mode_state_fields())
            # Maze parts (Smart Core V2 L2b): what part of the maze the robot is in, for the bridge's
            # get_maze_parts tool. Telemetry must not die on it: a failure is reported in the field.
            try:
                ms_dict["maze_parts"] = self._parts_locked()[1]
            except Exception as exc:  # noqa: BLE001
                self._why_warn("maze_parts", exc)
                ms_dict["maze_parts"] = {"available": False, "part": "unknown",
                                         "reason": f"maze parts not computable ({type(exc).__name__})"}
            # Snapshot the ring under the lock that protects decision writes.
            with self._decision_lock:
                decision_copy = [dict(entry, pose=dict(entry["pose"])) for entry in self._decision_log]
            ms_dict["decisions"] = decision_copy
            ms_dict["last_decision"] = dict(decision_copy[-1], pose=dict(decision_copy[-1]["pose"])) if decision_copy else None
            str_msg = String()
            str_msg.data = json.dumps(ms_dict)
            self.pub_state.publish(str_msg)

            # 3. /maze/markers: MarkerArray
            ma = MarkerArray()
            wall_marker = Marker()
            wall_marker.header.stamp = og.header.stamp
            wall_marker.header.frame_id = "map"
            wall_marker.ns = "walls"
            wall_marker.id = 0
            wall_marker.type = Marker.LINE_LIST
            wall_marker.action = Marker.ADD
            wall_marker.scale.x = 0.02
            wall_marker.color.r = 1.0
            wall_marker.color.a = 1.0

            for r in range(self.height):
                for c in range(self.width):
                    if self.maze_map.get_wall_state(r, c, Direction.NORTH) == WallState.WALL:
                        p1 = Point(x=c * self.cell_pitch, y=(r + 1) * self.cell_pitch, z=0.0)
                        p2 = Point(x=(c + 1) * self.cell_pitch, y=(r + 1) * self.cell_pitch, z=0.0)
                        wall_marker.points.extend([p1, p2])
                    if self.maze_map.get_wall_state(r, c, Direction.WEST) == WallState.WALL:
                        p1 = Point(x=c * self.cell_pitch, y=r * self.cell_pitch, z=0.0)
                        p2 = Point(x=c * self.cell_pitch, y=(r + 1) * self.cell_pitch, z=0.0)
                        wall_marker.points.extend([p1, p2])
            ma.markers.append(wall_marker)
            self.pub_markers.publish(ma)


def main(args=None):
    # Shutdown order matters (SIGSEGV on SIGTERM from scripts/e2e_down.sh, 2026-12-01). rclpy's own SIGINT/SIGTERM
    # handler shut the context down asynchronously, under the spinning executor (uncaught RCLError "failed to
    # initialize wait set: the given context is not valid", exit 1) and under the daemon autonomy thread, which
    # was never joined and was still inside rclpy while the interpreter finalised (SIGSEGV). We own both signals
    # instead: the handler only sets an event; the main thread then stops our thread, shuts the executor down
    # (waiting for in-flight callbacks), destroys the node and only then shuts rclpy down.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def _on_signal(signum, frame):
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_signal)
    node = None
    executor = None
    try:
        node = EchoMazeBrainNode()
        # /agent/motion blocks its callback for a whole primitive. On the default SingleThreadedExecutor (rclpy.spin)
        # that starves every other callback of this node for the move. Measured 2026-11-23 against a fake bridge: the
        # goal-response future never ran, so the brain answered "timeout sending goal" 5 s later although the robot
        # HAD turned, and /range/front never arrived, so a FWD was refused as "telemetry silent". Every callback is
        # in the ReentrantCallbackGroup behind self._lock or self._range_lock, and the ROS test harness
        # (test_brain_node_modes.Harness) has always spun this node on a MultiThreadedExecutor.
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        shutdown_node(node, executor)


def shutdown_node(node, executor) -> None:
    """Ordered teardown: own thread -> executor (waits for running callbacks) -> node -> rclpy context."""
    if node is not None:
        node.stop_background()
    if executor is not None:
        executor.shutdown(timeout_sec=SHUTDOWN_JOIN_S)
    if node is not None:
        node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

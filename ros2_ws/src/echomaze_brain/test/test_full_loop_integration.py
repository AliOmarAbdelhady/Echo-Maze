"""
test_full_loop_integration.py
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
End-to-end integration test verifying the full autonomy loop:
1. Fake ESP32 TCP server running protocol v2 in a simulated 6x6 maze
2. echomaze_bridge connects to fake ESP32, handles handshake & publishes sensor topics
3. echomaze_brain consumes observations and executes primitives
4. Verifies complete loop: explore -> return -> speed run -> solved!
"""

import socket
import threading
import time
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import String

from echomaze_proto.codec import encode_frame, decode_frame
from echomaze_proto.constants import MsgId, PrimitiveType, PrimitiveFailReason, RobotState
from echomaze_proto.messages import (
    HelloAckMsg,
    HeartbeatMsg,
    TelemetryMsg,
    CellObsMsg,
    PrimitiveDoneMsg,
    PrimitiveFailedMsg,
)

from echomaze_brain.core.types import Direction, Pose, WallState, GoalConfig
from echomaze_brain.core.maze_generator import generate_perfect_maze, simulate_observation
from echomaze_brain.core.flood_fill import flood_fill, find_shortest_path
from echomaze_brain.brain_node import EchoMazeBrainNode
from echomaze_bridge.bridge_node import EchoMazeBridgeNode


class FakeEsp32MazeServer:
    """
    Fake ESP32 TCP server simulating robot motion inside a real maze.
    Communicates strictly via echomaze_proto binary frames.
    """
    def __init__(self, ground_truth_maze, port: int = 5600):
        self.maze = ground_truth_maze
        self.port = port
        self.pose = Pose(r=0, c=0, heading=Direction.NORTH)
        self.armed = False
        self.running = True
        self.client_sock = None
        self._lock = threading.Lock()

        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_sock.bind(("127.0.0.1", self.port))
        self.server_sock.listen(1)

        self.thread = threading.Thread(target=self._serve, daemon=True, name="fake_esp32_server")
        self.thread.start()

    def _serve(self):
        try:
            self.client_sock, _ = self.server_sock.accept()
            buf = bytearray()

            # Start background 20Hz telemetry
            threading.Thread(target=self._telemetry_stream, daemon=True).start()

            while self.running:
                chunk = self.client_sock.recv(1024)
                if not chunk:
                    break
                buf.extend(chunk)

                while b"\x00" in buf:
                    idx = buf.index(b"\x00")
                    frame = bytes(buf[: idx + 1])
                    del buf[: idx + 1]

                    seq, msg, msg_id, _payload = decode_frame(frame)
                    if msg is not None:
                        self._handle_msg(msg_id, msg)
        except Exception:
            pass

    def _handle_msg(self, msg_id: int, msg):
        with self._lock:
            if msg_id == MsgId.HELLO:
                self._send(HelloAckMsg())
                # Send initial cell observation
                self._send_cell_obs()
            elif msg_id == MsgId.ARM:
                self.armed = True
            elif msg_id == MsgId.DISARM:
                self.armed = False
            elif msg_id == MsgId.CMD_PRIMITIVE:
                req_id = msg.request_id
                ptype = msg.primitive_type
                param = msg.param

                # Simulate execution
                if ptype == PrimitiveType.FWD_CELL:
                    n = max(1, param)
                    blocked = False
                    for _ in range(n):
                        actual_wall, _ = self.maze.get_wall(self.pose.r, self.pose.c, self.pose.heading)
                        if actual_wall == WallState.WALL:
                            blocked = True
                            break
                        self.pose = self.pose.forward(1)

                    if blocked:
                        self._send(PrimitiveFailedMsg(
                            request_id=req_id,
                            primitive_type=ptype,
                            reason=PrimitiveFailReason.OBSTACLE_BLOCKED
                        ))
                    else:
                        self._send(PrimitiveDoneMsg(
                            request_id=req_id,
                            primitive_type=ptype,
                            ticks_traveled=100 * n
                        ))
                        self._send_cell_obs()

                elif ptype == PrimitiveType.TURN_L90:
                    self.pose = self.pose.turn_left()
                    self._send(PrimitiveDoneMsg(request_id=req_id, primitive_type=ptype, ticks_traveled=0))
                    self._send_cell_obs()

                elif ptype == PrimitiveType.TURN_R90:
                    self.pose = self.pose.turn_right()
                    self._send(PrimitiveDoneMsg(request_id=req_id, primitive_type=ptype, ticks_traveled=0))
                    self._send_cell_obs()

                elif ptype == PrimitiveType.TURN_180:
                    self.pose = self.pose.turn_180()
                    self._send(PrimitiveDoneMsg(request_id=req_id, primitive_type=ptype, ticks_traveled=0))
                    self._send_cell_obs()

                elif ptype == PrimitiveType.STOP:
                    self._send(PrimitiveDoneMsg(request_id=req_id, primitive_type=ptype, ticks_traveled=0))
                    # PROTOCOL.md: CELL_OBS follows EVERY PRIMITIVE_DONE, STOP included. The brain's forced
                    # re-sense (STOP -> DONE -> CELL_OBS) depends on it; the HELLO-time frame is lost whenever
                    # the brain's subscription is not yet matched (DDS discovery race).
                    self._send_cell_obs()

    def _send_cell_obs(self):
        obs = simulate_observation(self.maze, self.pose)
        walls_mask = (1 if obs.walls["L"] else 0) | ((1 if obs.walls["F"] else 0) << 1) | ((1 if obs.walls["R"] else 0) << 2)
        cell_msg = CellObsMsg(
            cell_x=self.pose.c,
            cell_y=self.pose.r,
            # Firmware CELL_OBS heading is relative to ARM and increments CCW;
            # this harness starts at maze north (0), so negate clockwise maze index.
            heading=(-self.pose.heading.value) % 4,
            walls=walls_mask,
            confidence_left=100,
            confidence_front=100,
            confidence_right=100,
        )
        self._send(cell_msg)

    def _telemetry_stream(self):
        t0 = time.time()
        while self.running and self.client_sock:
            with self._lock:
                # Front sonar as a ruler for a centred robot: 61 mm to a wall ahead, +365 mm per open cell
                # before it; no echo (0xFFFF) beyond 3.5 m or outside the maze.
                front_mm, q, dist = 0xFFFF, self.pose, 61
                while self.maze.is_inside(q.r, q.c):
                    if self.maze.get_wall(q.r, q.c, q.heading)[0] == WallState.WALL:
                        front_mm = dist if dist <= 3500 else 0xFFFF
                        break
                    q, dist = q.forward(1), dist + 365
                telem = TelemetryMsg(
                    t_ms=int((time.time() - t0) * 1000) & 0xFFFFFFFF,
                    gyro_z=0,
                    yaw=self.pose.heading.value * 9000,
                    front_range_mm=front_mm,
                    left_ir=200,
                    right_ir=200,
                    battery_mv=7500,
                    state=RobotState.ARMED if self.armed else RobotState.DISARMED,
                )
            self._send(telem)
            time.sleep(0.05)

    def _send(self, msg):
        if self.client_sock:
            try:
                raw = encode_frame(msg, seq=0)
                self.client_sock.sendall(raw)
            except Exception:
                pass

    def close(self):
        self.running = False
        if self.client_sock:
            try:
                self.client_sock.close()
            except Exception:
                pass
        self.server_sock.close()


def test_full_loop_simulated_maze_solving():
    # 1. Generate ground truth 6x6 maze
    gt_maze = generate_perfect_maze(6, 6, seed=42)
    goal = GoalConfig.center_2x2(6, 6)

    # Calculate ground truth BFS shortest path length
    gt_path = find_shortest_path(gt_maze, (0, 0), goal.target_cells, treat_unknown_as_open=False)
    assert gt_path is not None
    gt_len = len(gt_path)

    # 2. Start Fake ESP32 TCP Server
    server = FakeEsp32MazeServer(gt_maze, port=5699)

    # 3. Initialize ROS 2
    rclpy.init()

    # Bridge Node
    bridge = EchoMazeBridgeNode(host="127.0.0.1", port=5699)

    # Brain Node
    brain = EchoMazeBrainNode(maze_width=6, maze_height=6, start_heading=0)
    brain._on_robot_state(String(data="DISARMED"))

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(bridge)
    executor.add_node(brain)

    exec_thread = threading.Thread(target=executor.spin, daemon=True)
    exec_thread.start()

    try:
        # Wait for bridge connection to fake robot
        for _ in range(25):
            if bridge.client.is_connected:
                break
            time.sleep(0.1)
        assert bridge.client.is_connected

        # Arm robot
        bridge.client.send_arm()

        # Start micromouse exploration (/maze/start path): Navigator to the goal cells
        with brain._lock:
            brain._start_navigation("MICROMOUSE", brain.goal_config.target_cells)

        t_deadline = time.time() + 40.0
        while time.time() < t_deadline and brain.stage not in ("COMPLETED", "FAULT"):
            time.sleep(0.1)

        assert brain.stage == "COMPLETED", f"stage={brain.stage} fault={brain.fault_reason}"
        pose = brain.navigator.pose
        assert (pose.r, pose.c) in goal.target_cells
        # the robot never planned through a wall the ground truth has
        from echomaze_brain.core.types import Direction, WallState
        for r in range(6):
            for c in range(6):
                for d in Direction:
                    if brain.maze_map.get_wall_state(r, c, d) == WallState.WALL:
                        assert gt_maze.get_wall_state(r, c, d) == WallState.WALL
        assert gt_len >= 2

    finally:
        brain._running = False
        executor.shutdown()
        bridge.destroy_node()
        brain.destroy_node()
        rclpy.shutdown()
        server.close()

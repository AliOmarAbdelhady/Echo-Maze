#!/usr/bin/env python3
"""Record FWD_CELL x1 + TURN_R90 with Gazebo pose, joint, and contact streams.

Run against a live diagnostic world and the copied v2.2 native_sim process.
This script sends only firmware protocol commands; it never commands Gazebo
motion or teleports the robot.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import select
import socket
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import fw_capture
from echomaze_proto.codec import decode_frame, encode_frame, StreamParser
from echomaze_proto.constants import MsgId, PrimitiveType
from echomaze_proto.messages import (
    ArmMsg, CellObsMsg, CmdPrimitiveMsg, HeartbeatMsg, HelloMsg,
    PrimitiveDoneMsg, PrimitiveFailedMsg, TelemetryMsg,
)

ROOT = Path(__file__).resolve().parents[4]
RAW_ROOT = Path(__file__).resolve().parent / "raw"
JOINTS = ("left_front", "left_rear", "right_front", "right_rear")


def wrap(rad: float) -> float:
    return (rad + math.pi) % (2 * math.pi) - math.pi


def parse_pose(block: str):
    m = re.search(
        r'pose \{\s*name: "echomaze_robot".*?position \{(.*?)\}.*?orientation \{(.*?)\}',
        block, re.S,
    )
    if not m:
        return None

    def val(text: str, key: str, default=0.0):
        q = re.search(rf'\b{key}:\s*([-+0-9.eE]+)', text)
        return float(q.group(1)) if q else default

    qz, qw = val(m.group(2), "z"), val(m.group(2), "w", 1.0)
    st = re.search(r'stamp \{\s*sec:\s*(\d+)\s*nsec:\s*(\d+)', block)
    sim_t = int(st.group(1)) + int(st.group(2)) * 1e-9 if st else None
    return {
        "sim_t": sim_t,
        "host_monotonic": time.monotonic(),
        "x": val(m.group(1), "x"),
        "y": val(m.group(1), "y"),
        "z": val(m.group(1), "z"),
        "yaw": 2.0 * math.atan2(qz, qw),
    }


class TopicCapture:
    def __init__(self, container: str, topic: str, path: Path):
        self.path = Path(path)
        self.samples = deque(maxlen=100000)
        self.lock = threading.Lock()
        cmd = [
            "docker", "exec", "-i", container, "bash", "-lc",
            "source /opt/ros/jazzy/setup.bash 2>/dev/null; stdbuf -oL -eL gz topic -e -t " + topic,
        ]
        self.proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, bufsize=1,
        )
        self.thread = threading.Thread(target=self._copy, daemon=True)
        self.thread.start()

    def _copy(self):
        block = []
        prefix = ""
        with self.path.open("w", buffering=1) as out:
            for line in self.proc.stdout:
                if self.path.name == "cmd_vel.txt":
                    if line.startswith("linear {"):
                        out.write(f"# host_monotonic={time.monotonic():.9f} host_epoch={time.time():.9f}\n")
                    out.write(line)
                    continue
                if line.startswith("header {"):
                    if block:
                        self._finish(block, prefix)
                    prefix = f"# host_monotonic={time.monotonic():.9f} host_epoch={time.time():.9f}\n"
                    block = [line]
                    out.write(prefix)
                    out.write(line)
                else:
                    if not block:
                        prefix = f"# host_monotonic={time.monotonic():.9f} host_epoch={time.time():.9f}\n"
                    block.append(line)
                    out.write(line)
            if block:
                self._finish(block, prefix)

    def _finish(self, block, prefix):
        if "dynamic_pose/info" not in self.proc.args[-1]:
            return
        pose = parse_pose("".join(block))
        if pose:
            with self.lock:
                self.samples.append(pose)

    def latest(self):
        with self.lock:
            return dict(self.samples[-1]) if self.samples else None

    def rtf(self, h0, h1):
        """Gazebo real-time factor over a host_monotonic window (sim stamp delta / host delta)."""
        with self.lock:
            sel = [s for s in self.samples if h0 <= s["host_monotonic"] <= h1 and s.get("sim_t") is not None]
        if len(sel) < 2 or sel[-1]["host_monotonic"] <= sel[0]["host_monotonic"]:
            return None
        return round((sel[-1]["sim_t"] - sel[0]["sim_t"]) / (sel[-1]["host_monotonic"] - sel[0]["host_monotonic"]), 4)

    def wait_latest(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pose = self.latest()
            if pose:
                return pose
            time.sleep(0.01)
        raise TimeoutError(f"no pose samples from {self.proc.args[-1]}")

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()


class FirmwareClient:
    def __init__(self, pose: TopicCapture, port=5000):
        self.pose = pose
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=3)
        self.sock.setblocking(False)
        self.parser = StreamParser()
        self.seq = 0
        self.session_start = time.monotonic()
        self.next_hb = self.session_start
        self.state = None
        self.events = deque()
        self.observations = deque()
        self.hello = False
        self.cap = fw_capture.get(fw_capture.default_label()); self.conn = self.cap.new_conn()
        self._send(HelloMsg())
        self._pump_until(lambda: self.hello, 3.0)
        self._send(ArmMsg(session_id=0xE502))
        self._pump_until(lambda: self.state == 1, 2.0)

    def _send(self, message):
        self.cap.on_send(self.seq, message, self.conn)
        self.sock.sendall(encode_frame(message, self.seq))
        self.seq = (self.seq + 1) & 0xFFFF

    def _heartbeat(self):
        now = time.monotonic()
        if now >= self.next_hb:
            self._send(HeartbeatMsg(int((now - self.session_start) * 1000)))
            self.next_hb = now + 0.05

    def _drain(self, wait=0.01):
        if not select.select([self.sock], [], [], wait)[0]:
            return
        data = self.sock.recv(8192)
        if not data:
            raise EOFError("native_sim TCP closed")
        for frame in self.parser.feed(data):
            try:
                _, msg, msg_id, _ = decode_frame(frame)
            except Exception as e:
                self.cap.on_decode_error(e, frame, self.conn)
                continue
            self.cap.on_frame(msg_id, msg, self.conn)
            if msg_id == MsgId.HELLO_ACK:
                self.hello = True
            elif msg_id == MsgId.TELEMETRY and isinstance(msg, TelemetryMsg):
                self.state = msg.state
            elif msg_id in (MsgId.PRIMITIVE_DONE, MsgId.PRIMITIVE_FAILED):
                self.events.append(msg)
            elif msg_id == MsgId.CELL_OBS and isinstance(msg, CellObsMsg):
                self.observations.append(msg)

    def _pump_until(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not predicate():
            self._heartbeat()
            self._drain(0.01)
        if not predicate():
            raise TimeoutError("firmware handshake/ARM timed out")

    def primitive(self, request_id, kind, param, label, timeout=12.0):
        start_t = time.monotonic()
        start_epoch = time.time()
        before = self.pose.wait_latest()
        self._send(CmdPrimitiveMsg(
            request_id=request_id, primitive_type=kind, param=param,
        ))
        event = None
        deadline = start_t + timeout
        while time.monotonic() < deadline and event is None:
            self._heartbeat()
            self._drain(0.01)
            if self.events:
                event = self.events.popleft()
        event_t = time.monotonic()
        event_epoch = time.time()
        self._pump_until(lambda: time.monotonic() >= event_t + 0.7, 0.8)
        after = self.pose.wait_latest()
        obs = self.observations[-1] if self.observations else None
        t_end_cap = time.monotonic()
        rec = {
            "label": label,
            "request_id": request_id,
            "event": type(event).__name__ if event else None,
            "reason": getattr(event, "reason", None),
            "before": before,
            "after": after,
            "delta_xy_mm": [
                round((after["x"] - before["x"]) * 1000, 2),
                round((after["y"] - before["y"]) * 1000, 2),
            ],
            "delta_yaw_deg": round(math.degrees(wrap(after["yaw"] - before["yaw"])), 3),
            "cell_obs_heading": getattr(obs, "heading", None),
            "rtf": self.pose.rtf(start_t, event_t) if hasattr(self.pose, "rtf") else None,
            "fw": self.cap.summary(start_t, t_end_cap),
            "adapter_front_(t_rel,raw,post_fault,valid,median,gen)": fw_capture.adapter_front_window(None, start_t, t_end_cap),
            "host_started": start_t,
            "host_finished": event_t,
            "host_started_epoch": start_epoch,
            "host_finished_epoch": event_epoch,
        }
        return rec

    def close(self):
        try:
            self._send(HeartbeatMsg(int((time.monotonic() - self.session_start) * 1000)))
            self._send(CmdPrimitiveMsg(
                request_id=0xFFFF, primitive_type=PrimitiveType.STOP, param=0,
            ))
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                self._heartbeat()
                self._drain(0.01)
        finally:
            self.sock.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--container", required=True, help="running Gazebo compose container ID/name")
    ap.add_argument("--label", required=True, choices=("maze", "open"))
    ap.add_argument("--out", type=Path, default=RAW_ROOT)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    run_dir = args.out / f"first_pivot_{args.label}"
    run_dir.mkdir(parents=True, exist_ok=True)

    world = TopicCapture(args.container, "/world/echomaze_world/dynamic_pose/info", run_dir / "pose.txt")
    joint = TopicCapture(args.container, "/world/echomaze_world/model/echomaze_robot/joint_state", run_dir / "joint_state.txt")
    cmd_vel = TopicCapture(args.container, "/cmd_vel", run_dir / "cmd_vel.txt")
    contact_topics = [
        ("chassis", "/world/echomaze_world/model/echomaze_robot/link/base_link/sensor/diag_contact_chassis/contact"),
        ("left_front", "/world/echomaze_world/model/echomaze_robot/link/left_front_wheel/sensor/diag_contact_left_front/contact"),
        ("left_rear", "/world/echomaze_world/model/echomaze_robot/link/left_rear_wheel/sensor/diag_contact_left_rear/contact"),
        ("right_front", "/world/echomaze_world/model/echomaze_robot/link/right_front_wheel/sensor/diag_contact_right_front/contact"),
        ("right_rear", "/world/echomaze_world/model/echomaze_robot/link/right_rear_wheel/sensor/diag_contact_right_rear/contact"),
    ]
    contacts = [TopicCapture(args.container, topic, run_dir / f"contact_{name}.txt") for name, topic in contact_topics]
    try:
        world.wait_latest()
        client = FirmwareClient(world)
        results = []
        if args.label == "maze":
            results.append(client.primitive(1, PrimitiveType.FWD_CELL, 1, "FWD_CELL x1 to (1,0)"))
        else:
            results.append(client.primitive(1, PrimitiveType.FWD_CELL, 1, "FWD_CELL x1 open-field"))
        results.append(client.primitive(2, PrimitiveType.TURN_R90, 0, "first TURN_R90"))
        with (run_dir / "events.jsonl").open("w") as out:
            for row in results:
                out.write(json.dumps(row, sort_keys=True) + "\n")
                print(json.dumps(row, sort_keys=True), flush=True)
        client.close()
    finally:
        world.stop()
        joint.stop()
        cmd_vel.stop()
        for cap in contacts:
            cap.stop()


if __name__ == "__main__":
    main()

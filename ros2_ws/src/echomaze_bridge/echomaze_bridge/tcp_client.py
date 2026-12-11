"""
tcp_client.py
~~~~~~~~~~~~~
Thread-safe TCP client managing protocol v2 wire connection to the EchoMaze robot.
Handles HELLO handshake, 20Hz heartbeat (default, configurable) keep-alive paced by wall time ("wall", the
hardware path) or by the firmware's own clock ("firmware", the Gazebo stack only - see HEARTBEAT_CLOCKS),
auto-reconnect with 0.5s-5.0s backoff, framing/CRC decoding, and dispatching callbacks.
"""

from __future__ import annotations
import logging
import socket
import struct
import threading
import time
from typing import Callable, Dict, Optional, Tuple

from echomaze_proto.codec import encode_frame, decode_frame
from echomaze_proto.constants import (
    Capability,
    MsgId,
    PrimitiveFailReason,
    PrimitiveType,
    PROTOCOL_MINOR_VERSION,
    PROTOCOL_VERSION,
    RobotState,
)
from echomaze_proto.messages import (
    BaseMessage,
    HelloMsg,
    HelloAckMsg,
    SetGeometryMsg,
    CmdHornMsg,
    HeartbeatMsg,
    ArmMsg,
    DisarmMsg,
    EstopMsg,
    CmdWheelsMsg,
    CmdPrimitiveMsg,
    PrimitiveDoneMsg,
    PrimitiveFailedMsg,
    TelemetryMsg,
    CellObsMsg,
    LogMsg,
    ErrorMsg,
)

logger = logging.getLogger("echomaze_bridge.tcp_client")

LINK_LOST_REASON = 6  # PrimitiveFailReason.LINK_LOST (protocol/echomaze_proto/constants.py)
MIN_HEADING_PROTOCOL_MINOR = 2  # v2.2 changed CELL_OBS.heading to ARM-relative CCW k (v2.3 firmware is compatible)

# What paces the heartbeat that feeds the firmware link watchdog (200 ms of the firmware's own clock):
#   "wall":     a dedicated thread at heartbeat_hz wall time - the hardware path (ESP32 millis() is wall time).
#   "firmware": one heartbeat per firmware TelemetryMsg (each one means the firmware's clock moved 20 ms).
#               Only the Gazebo stack sets this (scripts/e2e_up.sh): native_sim's clock is the sim time of
#               the last sensor datagram it consumed, which runs slower than wall time and catches up in
#               jumps, so a wall-paced heartbeat can leave more than 200 ms of firmware clock between feeds.
HEARTBEAT_CLOCKS = ("wall", "firmware")


class UnsupportedFirmwareVersion(RuntimeError):
    """Firmware does not expose the CELL_OBS heading semantics required by this client."""


class EchoMazeTcpClient:
    def __init__(
        self,
        host: str = "echomaze.local",
        port: int = 5000,
        min_backoff_s: float = 0.5,
        max_backoff_s: float = 5.0,
        heartbeat_hz: float = 20.0,
        heartbeat_clock: str = "wall",
        on_telemetry: Optional[Callable[[TelemetryMsg], None]] = None,
        on_cell_obs: Optional[Callable[[CellObsMsg], None]] = None,
        on_primitive_done: Optional[Callable[[PrimitiveDoneMsg], None]] = None,
        on_primitive_failed: Optional[Callable[[PrimitiveFailedMsg], None]] = None,
        on_connection_change: Optional[Callable[[bool], None]] = None,
    ):
        if heartbeat_clock not in HEARTBEAT_CLOCKS:
            raise ValueError(
                f"heartbeat_clock must be one of {sorted(HEARTBEAT_CLOCKS)}, got {heartbeat_clock!r}")
        self.host = host
        self.port = port
        self.min_backoff_s = min_backoff_s
        self.max_backoff_s = max_backoff_s
        self.heartbeat_hz = heartbeat_hz
        self.heartbeat_clock = heartbeat_clock

        self.on_telemetry = on_telemetry
        self.on_cell_obs = on_cell_obs
        self.on_primitive_done = on_primitive_done
        self.on_primitive_failed = on_primitive_failed
        self.on_connection_change = on_connection_change

        self._socket: Optional[socket.socket] = None
        self._seq = 0
        self._last_sent_seq = 0
        self._lock = threading.Lock()
        self._running = False
        self._connected = False
        self.fw_capabilities = 0
        self._protocol_error: Optional[str] = None
        self._worker_thread: Optional[threading.Thread] = None
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._hb_t0 = time.time()                 # wall uptime carried in the heartbeat payload
        self._hb_lock = threading.Lock()
        self._last_hb_fw_ms: Optional[int] = None  # firmware clock of the last telemetry-paced heartbeat

        # Pending primitive futures or events: request_id -> (event, result_dict)
        self._pending_primitives: Dict[int, Tuple[threading.Event, Dict]] = {}
        self._primitives_lock = threading.Lock()

        # Honest manual-wheels state (2026-11-18, design decision): the UI used to
        # display the REQUESTED wheels PWM as if applied while the firmware refused it
        # (wedge hold: HUD "255/255", motors 0). Track the last CMD_WHEELS put on the
        # wire and the firmware's latest rejection of one so the bridge can publish
        # the APPLIED value (0 while refused).
        self._wheels_lock = threading.Lock()
        self._last_wheels_cmd: Optional[Dict] = None     # {"l","r","seq","t","ttl_ms"}
        self._wheels_rejection: Optional[Dict] = None    # {"code","ref_seq","t"}

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def protocol_error(self) -> Optional[str]:
        """Last handshake incompatibility, if the peer's version is unsupported."""
        return self._protocol_error

    def start(self) -> None:
        """Starts the connection and worker threads."""
        if self._running:
            return
        self._running = True
        self._worker_thread = threading.Thread(target=self._connection_loop, daemon=True, name="echomaze_tcp_worker")
        self._worker_thread.start()

        self._heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True, name="echomaze_tcp_heartbeat")
        self._heartbeat_thread.start()

    def stop(self) -> None:
        """Stops the connection and worker threads."""
        self._running = False
        self._disconnect()
        if self._worker_thread and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=1.0)

    def emergency_close(self) -> None:
        """Shutdown path: stop heartbeats FIRST, send DISARM, then drop the TCP link immediately.
        The firmware's link watchdog / TCP-EOF handling cuts the motors; no joins, no delays."""
        self._running = False                      # heartbeat loop exits, no reconnects
        try:
            self.send_message(DisarmMsg(reason=0))
        except Exception:
            pass
        with self._lock:
            sock, self._socket = self._socket, None
            self._connected = False
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                sock.close()
            except Exception:
                pass
        self._fail_pending_primitives(LINK_LOST_REASON)

    def _next_seq(self) -> int:
        with self._lock:
            s = self._seq
            self._seq = (self._seq + 1) & 0xFFFF
            return s

    def _disconnect(self) -> None:
        with self._lock:
            if self._socket:
                try:
                    self._socket.close()
                except Exception:
                    pass
                self._socket = None
            if self._connected:
                self._connected = False
                with self._hb_lock:
                    self._last_hb_fw_ms = None
                logger.info("Disconnected from robot %s:%d", self.host, self.port)
                self._fail_pending_primitives(LINK_LOST_REASON)
                if self.on_connection_change:
                    try:
                        self.on_connection_change(False)
                    except Exception as e:
                        logger.error("Error in on_connection_change: %s", e)

    def _fail_pending_primitives(self, reason: int) -> None:
        """Link dropped: every in-flight primitive fails NOW with LINK_LOST (never left to time out)."""
        with self._primitives_lock:
            for evt, res in self._pending_primitives.values():
                if not evt.is_set():
                    res["success"] = False
                    res["ticks_traveled"] = 0
                    res["reason"] = reason
                    evt.set()

    def _connection_loop(self) -> None:
        backoff = self.min_backoff_s
        while self._running:
            try:
                logger.info("Attempting connection to %s:%d ...", self.host, self.port)
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(3.0)
                sock.connect((self.host, self.port))
                sock.settimeout(None)

                with self._lock:
                    self._socket = sock
                    self._connected = False

                # Send HELLO handshake
                hello = HelloMsg(
                    client_version_major=PROTOCOL_VERSION,
                    client_version_minor=PROTOCOL_MINOR_VERSION,
                )
                self.send_message(hello)

                backoff = self.min_backoff_s
                logger.info("TCP connected to %s:%d, awaiting compatible HELLO_ACK.", self.host, self.port)

                # Process incoming stream
                self._read_stream(sock)
                if self._running:
                    self._disconnect()   # stream ended (EOF/error): report link loss, fail in-flight primitives
                    time.sleep(backoff)

            except Exception as e:
                if self._running:
                    logger.warning("Connection failure (%s). Backing off %.1fs...", e, backoff)
                    self._disconnect()
                    time.sleep(backoff)
                    backoff = min(backoff * 2.0, self.max_backoff_s)

    def _read_stream(self, sock: socket.socket) -> None:
        buf = bytearray()
        while self._running:
            try:
                chunk = sock.recv(1024)
                if not chunk:
                    logger.warning("Robot closed TCP stream.")
                    break
                buf.extend(chunk)

                # Frame delimiter is 0x00
                while b"\x00" in buf:
                    idx = buf.index(b"\x00")
                    frame_bytes = bytes(buf[: idx + 1])
                    del buf[: idx + 1]

                    try:
                        seq, msg, msg_id, _payload = decode_frame(frame_bytes)
                        if msg is not None:
                            self._dispatch_message(msg_id, seq, msg)
                    except Exception as exc:
                        if isinstance(exc, UnsupportedFirmwareVersion):
                            self._protocol_error = str(exc)
                            logger.error("Unsupported robot protocol: %s", exc)
                            return
                        logger.warning("Frame decode error: %s (raw len %d)", exc, len(frame_bytes))
            except (socket.error, OSError) as sock_err:
                logger.warning("Socket read error: %s", sock_err)
                break

    def _dispatch_message(self, msg_id: int, seq: int, msg: BaseMessage) -> None:
        if isinstance(msg, TelemetryMsg):
            self._heartbeat_on_telemetry(msg.t_ms)      # no-op unless heartbeat_clock == "firmware"
            if self.on_telemetry:
                self.on_telemetry(msg)
        elif isinstance(msg, CellObsMsg):
            if self.on_cell_obs:
                self.on_cell_obs(msg)
        elif isinstance(msg, PrimitiveDoneMsg):
            with self._primitives_lock:
                entry = self._pending_primitives.get(msg.request_id)
                if entry:
                    evt, res = entry
                    res["success"] = True
                    res["ticks_traveled"] = msg.ticks_traveled
                    res["reason"] = 0
                    evt.set()
            if self.on_primitive_done:
                self.on_primitive_done(msg)
        elif isinstance(msg, PrimitiveFailedMsg):
            with self._primitives_lock:
                entry = self._pending_primitives.get(msg.request_id)
                if entry:
                    evt, res = entry
                    res["success"] = False
                    res["ticks_traveled"] = 0
                    res["reason"] = msg.reason
                    evt.set()
            if self.on_primitive_failed:
                self.on_primitive_failed(msg)
        elif isinstance(msg, HelloAckMsg):
            if (msg.fw_version_major != PROTOCOL_VERSION
                    or msg.fw_version_minor < MIN_HEADING_PROTOCOL_MINOR):
                raise UnsupportedFirmwareVersion(
                    f"firmware {msg.fw_version_major}.{msg.fw_version_minor} is incompatible; "
                    f"CELL_OBS ARM-relative heading requires protocol {PROTOCOL_VERSION}."
                    f"{MIN_HEADING_PROTOCOL_MINOR} or newer"
                )
            self._protocol_error = None
            self.fw_capabilities = int(msg.capabilities)
            self._connected = True
            logger.info("Compatible HELLO_ACK: fw %d.%d.%d, caps 0x%04X",
                        msg.fw_version_major, msg.fw_version_minor, msg.fw_version_patch, msg.capabilities)
            if self.on_connection_change:
                try:
                    self.on_connection_change(True)
                except Exception as e:
                    logger.error("Error in on_connection_change: %s", e)
        elif isinstance(msg, LogMsg):
            logger.info("[ROBOT LOG %d] %s", msg.level, msg.text)
        elif isinstance(msg, ErrorMsg):
            logger.warning("[ROBOT ERROR] ref_msg=%d seq=%d code=%d", msg.ref_msg_id, msg.ref_seq, msg.error_code)
            if msg.ref_msg_id == int(MsgId.CMD_WHEELS):
                with self._wheels_lock:
                    self._wheels_rejection = {
                        "code": int(msg.error_code), "ref_seq": int(msg.ref_seq),
                        "t": time.monotonic(),
                    }

    def _heartbeat_loop(self) -> None:
        period = 1.0 / self.heartbeat_hz
        while self._running:
            if self.heartbeat_clock == "wall" and self._connected:
                try:
                    self.send_message(self._wall_heartbeat())
                except Exception as e:
                    logger.debug("Failed sending heartbeat: %s", e)
            time.sleep(period)

    def _wall_heartbeat(self) -> HeartbeatMsg:
        return HeartbeatMsg(t_ms=int((time.time() - self._hb_t0) * 1000) & 0xFFFFFFFF)

    def _heartbeat_on_telemetry(self, t_ms: int) -> None:
        """heartbeat_clock == "firmware": answer every TelemetryMsg with a heartbeat.

        The firmware sends telemetry whenever ITS clock moved 20 ms (msg.t_ms is that clock), so feeds land at
        most one telemetry interval plus one loop step apart in the clock the watchdog measures, however
        slowly sim time runs and whenever it jumps; heartbeat_hz does not apply here. The only way to leave
        200 ms of firmware clock between feeds is a single loop step of almost that size."""
        if self.heartbeat_clock != "firmware" or not self._connected or not self._running:
            return
        with self._hb_lock:
            if self._last_hb_fw_ms == t_ms:
                return
            self._last_hb_fw_ms = t_ms
        try:
            self.send_message(self._wall_heartbeat())
        except Exception as e:
            logger.debug("Failed sending firmware-clock heartbeat: %s", e)

    def send_message(self, msg: BaseMessage) -> bool:
        """Encodes and transmits a message over the TCP stream."""
        with self._lock:
            if not self._socket:
                return False
            try:
                seq = self._seq
                self._seq = (self._seq + 1) & 0xFFFF
                raw = encode_frame(msg, seq=seq)
                self._socket.sendall(raw)
                self._last_sent_seq = seq
                return True
            except Exception as e:
                logger.error("Failed sending message %s: %s", msg.__class__.__name__, e)
                return False

    def send_arm(self, session_id: int = 1) -> bool:
        if not self._connected:
            return False
        return self.send_message(ArmMsg(session_id=session_id))

    @property
    def supports_geometry(self) -> bool:
        return bool(self.fw_capabilities & int(Capability.GEOMETRY))

    def send_geometry(self, inner_mm: int, pitch_mm: int) -> bool:
        """v2.3 SET_GEOMETRY: the owner's cell size. False when not connected or the firmware predates v2.3."""
        if not self._connected or not self.supports_geometry:
            return False
        return self.send_message(SetGeometryMsg(inner_mm=int(round(inner_mm)), pitch_mm=int(round(pitch_mm))))

    @property
    def supports_horn(self) -> bool:
        """v2.4 firmware with a buzzer fitted advertises CAP_HORN."""
        return bool(self.fw_capabilities & int(Capability.HORN))

    def send_horn(self, on: bool, ttl_ms: int) -> bool:
        """v2.4 CMD_HORN: on=True sounds the horn for ttl_ms (the firmware clamps it to 1..1000 ms) unless
        renewed; on=False silences it. False when not connected or the firmware has no horn."""
        if not self._connected or not self.supports_horn:
            return False
        ttl = max(0, min(0xFFFF, int(ttl_ms))) if on else 0
        return self.send_message(CmdHornMsg(on=1 if on else 0, ttl_ms=ttl))

    def send_disarm(self, reason: int = 0) -> bool:
        return self.send_message(DisarmMsg(reason=reason))

    def send_estop(self, source: int = 0) -> bool:
        return self.send_message(EstopMsg(source=source))

    def send_cmd_wheels(self, left: int, right: int, ttl_ms: int = 300) -> bool:
        if not self._connected:
            return False
        left = max(-255, min(255, left))
        right = max(-255, min(255, right))
        ok = self.send_message(CmdWheelsMsg(left=left, right=right, ttl_ms=ttl_ms))
        if ok:
            with self._wheels_lock:
                self._last_wheels_cmd = {
                    "l": left, "r": right, "seq": self._last_sent_seq,
                    "t": time.monotonic(), "ttl_ms": ttl_ms,
                }
        return ok

    def last_wheels_command(self) -> Optional[Dict]:
        """Copy of the last CMD_WHEELS sent on the wire (None if never)."""
        with self._wheels_lock:
            return dict(self._last_wheels_cmd) if self._last_wheels_cmd else None

    def wheels_rejection(self) -> Optional[Dict]:
        """Copy of the firmware's latest ERROR for a CMD_WHEELS (None if none arrived)."""
        with self._wheels_lock:
            return dict(self._wheels_rejection) if self._wheels_rejection else None

    def send_cmd_primitive(self, request_id: int, primitive_type: int, param: int = 0) -> bool:
        if not self._connected:
            return False
        return self.send_message(CmdPrimitiveMsg(request_id=request_id, primitive_type=primitive_type, param=param))

    def execute_primitive_sync(
        self,
        request_id: int,
        primitive_type: int,
        param: int = 0,
        timeout: float = 10.0,
        *,
        cancel_requested: Optional[Callable[[], bool]] = None,
    ) -> Dict:
        """Sends primitive command and synchronously waits for result."""
        evt = threading.Event()
        res = {"success": False, "ticks_traveled": 0, "reason": 0}
        with self._primitives_lock:
            self._pending_primitives[request_id] = (evt, res)

        try:
            if cancel_requested is not None and cancel_requested():
                return {**res, "cancelled": True}
            ok = self.send_cmd_primitive(request_id, primitive_type, param)
            if not ok:
                res["reason"] = LINK_LOST_REASON if not self._connected else 99  # not connected = link lost
                return res
            if cancel_requested is None:
                if not evt.wait(timeout=timeout):
                    res["reason"] = 2
                return res
            deadline = time.monotonic() + timeout
            stop_sent = False
            while not evt.is_set():
                if cancel_requested() and not stop_sent:
                    # The firmware acknowledges preemption on the original request.
                    # A racing standalone STOP DONE uses a separate request ID.
                    stop_id = 0 if request_id != 0 else 65535
                    if not self.send_cmd_primitive(stop_id, PrimitiveType.STOP, 0):
                        res["reason"] = LINK_LOST_REASON if not self._connected else 99
                        return res
                    stop_sent = True
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    res["reason"] = 2
                    break
                evt.wait(timeout=min(0.02, remaining))
            if stop_sent and not res["success"] and res["reason"] == PrimitiveFailReason.DISARMED_ABORT:
                res["cancelled"] = True
                return res
            return res
        finally:
            with self._primitives_lock:
                self._pending_primitives.pop(request_id, None)

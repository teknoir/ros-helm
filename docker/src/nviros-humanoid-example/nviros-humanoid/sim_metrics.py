"""Platform telemetry for the Isaac Sim humanoid: an MQTT 3.1.1 publisher, route
geometry and the telemetry model.

Standard library only (json, math, re, socket, threading, time): this module is
imported by ``warehouse_humanoid_ros2_teleop.py`` inside Isaac Sim's Python,
which has no third-party packages, and unit-tested on hosts without Isaac Sim.

Contents:
- encode_remaining_length / encode_connect / encode_publish: the MQTT packets a
  publish-only client needs.
- MetricsPublisher: a daemon thread that keeps the newest metrics document
  connected to a broker and publishes it, reconnecting with a backoff.
- route_position: progress and cross-track error along a patrol loop.
- tilt_degrees: base tilt from the orientation, in degrees.
- SimTelemetry: the simulated robot's state (energy model, counters, faults)
  and the platform ``Metrics`` document built from it.
"""

from __future__ import annotations

import json
import math
import re
import socket
import threading
import time
from collections import deque

METRIC_ID_RE = re.compile(r"^[a-zA-Z_:][a-zA-Z0-9_:]*$")
RESERVED_LABELS = frozenset({"app", "job", "instance", "device_id", "teknoir_org_plugin"})
# Label values: only these characters survive; anything else becomes "_".
LABEL_VALUE_INVALID_RE = re.compile(r"[^A-Za-z0-9_.:/-]")

MODES = ("PATROL", "TELEOP", "RECOVERING", "DONE", "IDLE")
FAULTS = ("FALL", "REPEATED_FALLS", "SIM_SLOW")

MAX_REMAINING_LENGTH = 268435455  # 0xFF 0xFF 0xFF 0x7F


# -----------------------------------------------------------------------------
# MQTT 3.1.1 (publish only)
# -----------------------------------------------------------------------------
def encode_remaining_length(n: int) -> bytes:
    """MQTT variable-length integer (1 to 4 bytes)."""
    n = int(n)
    if n < 0 or n > MAX_REMAINING_LENGTH:
        raise ValueError(f"remaining length out of range: {n}")
    encoded = bytearray()
    while True:
        digit = n % 128
        n //= 128
        if n > 0:
            digit |= 0x80
        encoded.append(digit)
        if n == 0:
            return bytes(encoded)


def _mqtt_string(value: str) -> bytes:
    """A UTF-8 string with the MQTT 2-byte length prefix."""
    data = value.encode("utf-8")
    if len(data) > 0xFFFF:
        raise ValueError(f"MQTT string longer than 65535 bytes: {len(data)}")
    return len(data).to_bytes(2, "big") + data


def encode_connect(client_id: str, keepalive_s: int = 60) -> bytes:
    """A CONNECT packet: MQTT 3.1.1, clean session, no will, no username/password."""
    keepalive = int(keepalive_s)
    if not 0 <= keepalive <= 0xFFFF:
        raise ValueError(f"keepalive out of range: {keepalive}")
    variable_header = b"\x00\x04MQTT" + b"\x04" + b"\x02" + keepalive.to_bytes(2, "big")
    body = variable_header + _mqtt_string(client_id)
    return b"\x10" + encode_remaining_length(len(body)) + body


def encode_publish(topic: str, payload: bytes) -> bytes:
    """A PUBLISH packet: QoS 0, not retained, no packet identifier."""
    topic_bytes = topic.encode("utf-8")
    if len(topic_bytes) > 0xFFFF:
        raise ValueError(f"topic longer than 65535 bytes: {len(topic_bytes)}")
    body = len(topic_bytes).to_bytes(2, "big") + topic_bytes + bytes(payload)
    return b"\x30" + encode_remaining_length(len(body)) + body


def _recv_exact(sock: socket.socket, count: int) -> bytes:
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("connection closed while reading the CONNACK")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


class MetricsPublisher:
    """Publish the newest metrics payload to an MQTT broker from a daemon thread.

    One thread owns the socket: it connects, reads the CONNACK, then publishes
    each new payload :meth:`submit` stores (replacing any payload not sent yet)
    and pings when the broker is idle. Socket errors close the connection and
    retry with an exponential backoff; the payload that failed is dropped.
    """

    keepalive_s = 60

    def __init__(
        self,
        host: str,
        port: int,
        topic: str,
        client_id: str,
        connect_timeout_s: float = 3.0,
        max_backoff_s: float = 30.0,
    ):
        self.host = str(host)
        self.port = int(port)
        self.topic = str(topic)
        self.client_id = str(client_id)
        self.connect_timeout_s = float(connect_timeout_s)
        self.max_backoff_s = float(max_backoff_s)

        self._lock = threading.Lock()
        self._payload = None  # newest payload not sent yet
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sock: socket.socket | None = None
        self._connected = False
        self._sent = 0
        self._state: bool | None = None  # last logged connection state
        self._connack_ok = False

    # -- API -----------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def sent(self) -> int:
        return self._sent

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="metrics-mqtt", daemon=True)
        self._thread.start()

    def submit(self, payload: bytes) -> None:
        """Store the newest payload; never blocks and never raises."""
        try:
            with self._lock:
                self._payload = bytes(payload)
            self._wake.set()
        except Exception:
            pass

    def close(self) -> None:
        """Stop the thread (join with a 2 s timeout) and close the socket."""
        self._stop.set()
        self._wake.set()
        thread = self._thread
        if thread is not None:
            thread.join(2.0)
            self._thread = None
        self._close_socket()

    # -- internals -----------------------------------------------------------
    def _take_payload(self):
        with self._lock:
            payload = self._payload
            self._payload = None
        return payload

    def _set_connected(self, connected: bool, error=None) -> None:
        """Record the state and log only a change of it."""
        self._connected = connected
        if connected:
            if self._state is not True:
                self._state = True
                print(f"[metrics] connected to {self.host}:{self.port}")
        elif self._state is not False:
            self._state = False
            print(f"[metrics] disconnected: {error}; retrying")

    def _close_socket(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass

    def _drain(self, sock: socket.socket) -> None:
        """Discard anything the broker sent; raise once it has closed the socket."""
        try:
            sock.settimeout(0.0)
            while True:
                data = sock.recv(4096)
                if not data:
                    raise ConnectionError("broker closed the connection")
        except (BlockingIOError, InterruptedError):
            pass
        finally:
            try:
                sock.settimeout(self.connect_timeout_s)
            except OSError:
                pass

    def _run(self) -> None:
        backoff = 1.0
        while not self._stop.is_set():
            self._connack_ok = False
            try:
                self._session()
            except Exception as exc:
                self._set_connected(False, exc)
            finally:
                self._close_socket()
            if self._connack_ok:
                backoff = 1.0  # reset after a successful CONNACK
            if self._stop.is_set():
                break
            if self._stop.wait(backoff):
                break
            backoff = min(backoff * 2.0, self.max_backoff_s)
        self._close_socket()
        self._connected = False

    def _session(self) -> None:
        """Connect and publish until the socket fails or :meth:`close` stops it."""
        sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
        self._sock = sock
        sock.settimeout(self.connect_timeout_s)
        sock.sendall(encode_connect(self.client_id, self.keepalive_s))

        connack = _recv_exact(sock, 4)
        if connack[0] != 0x20 or connack[1] != 0x02:
            raise ConnectionError(f"unexpected CONNACK: {connack!r}")
        if connack[3] != 0:
            raise ConnectionError(f"CONNACK refused, return code {connack[3]}")
        self._connack_ok = True
        self._set_connected(True)

        ping_interval = self.keepalive_s / 2.0
        last_send = time.monotonic()
        while not self._stop.is_set():
            payload = self._take_payload()
            if payload is not None:
                sock.sendall(encode_publish(self.topic, payload))
                with self._lock:
                    self._sent += 1
                last_send = time.monotonic()
                self._drain(sock)
                continue

            now = time.monotonic()
            wait = ping_interval - (now - last_send)
            if wait <= 0.0:
                sock.sendall(b"\xc0\x00")  # PINGREQ; the PINGRESP is drained
                last_send = now
                wait = ping_interval
            # Wake up for a new payload, or to ping; never block for long.
            self._wake.wait(min(wait, 0.5))
            self._wake.clear()
            self._drain(sock)


# -----------------------------------------------------------------------------
# Route geometry
# -----------------------------------------------------------------------------
def route_position(points, loop: bool, segment_index: int, x: float, y: float):
    """Progress and cross-track error on the route.

    Returns ``(progress_percent, cross_track_m, route_length_m)``. The segments
    are ``i -> i+1`` plus ``last -> first`` when ``loop`` (the numbering of
    ``PurePursuit.segment_index``). ``segment_index`` is clamped to the route.
    """
    pts = [(float(px), float(py)) for px, py in points]
    count = len(pts)
    if count < 2:
        return 0.0, 0.0, 0.0

    segment_count = count if loop else count - 1
    lengths = []
    for index in range(segment_count):
        p0 = pts[index]
        p1 = pts[(index + 1) % count]
        lengths.append(math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
    total = sum(lengths)

    segment = max(0, min(int(segment_index), segment_count - 1))
    p0 = pts[segment]
    p1 = pts[(segment + 1) % count]
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    length = lengths[segment]
    if length < 1e-9:
        along = 0.0
    else:
        along = ((x - p0[0]) * dx + (y - p0[1]) * dy) / (length * length)
        along = max(0.0, min(1.0, along))
    cross_track = math.hypot(x - (p0[0] + along * dx), y - (p0[1] + along * dy))

    if total < 1e-9:
        return 0.0, cross_track, 0.0
    arc = sum(lengths[:segment]) + along * length
    progress = max(0.0, min(100.0, 100.0 * arc / total))
    return progress, cross_track, total


def tilt_degrees(quat_wxyz) -> float:
    """Angle between the body z-axis and world z, in degrees.

    ``quat_wxyz`` is ``(w, x, y, z)``, the order of the quaternion returned by
    ``base_pose()`` in the main script.
    """
    w, x, y, z = (float(value) for value in quat_wxyz[:4])
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-9:
        return 0.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # Body z axis in the world: the (2, 2) element of the rotation matrix.
    r22 = 1.0 - 2.0 * (x * x + y * y)
    r22 = max(-1.0, min(1.0, r22))
    return math.degrees(math.acos(r22))


# -----------------------------------------------------------------------------
# Telemetry model
# -----------------------------------------------------------------------------
class SimTelemetry:
    """The simulated robot's state and the platform ``Metrics`` document.

    The energy model is a simulation of the H1's 864 Wh pack, not a
    measurement: it draws ``idle_w + walk_w_per_mps * |speed|`` watts over sim
    time, so at 0.7 m/s one pack lasts about 2.6 simulated hours.
    """

    def __init__(
        self,
        pack_wh: float = 864.0,
        idle_w: float = 120.0,
        walk_w_per_mps: float = 300.0,
        swap_below_percent: float = 20.0,
        quality_window_s: float = 60.0,
    ):
        self.pack_wh = float(pack_wh)
        self.idle_w = float(idle_w)
        self.walk_w_per_mps = float(walk_w_per_mps)
        self.swap_below_percent = float(swap_below_percent)
        self.quality_window_s = float(quality_window_s)

        self.soc = 100.0  # percent
        self.distance_m = 0.0
        self.falls = 0
        self.resets = 0
        self.swaps = 0
        self.loops = 0

        self._prev_xy = None
        self._prev_t = None
        self._now = 0.0  # sim time of the last tick
        self._last_reset_t = None
        self._fall_times: deque = deque()
        self._cross: deque = deque()

    # -- inputs --------------------------------------------------------------
    def on_tick(self, sim_t, x, y, speed_mps, cross_track_m) -> None:
        """One pose sample (about 20 per sim second)."""
        sim_t = float(sim_t)
        x = float(x)
        y = float(y)
        if self._prev_xy is not None:
            travelled = math.hypot(x - self._prev_xy[0], y - self._prev_xy[1])
            # A jump over 2 m is the robot being reset, not travel.
            if travelled <= 2.0:
                self.distance_m += travelled
            dt = sim_t - self._prev_t if self._prev_t is not None else 0.0
            if dt > 0.0:
                draw_w = self.idle_w + self.walk_w_per_mps * abs(float(speed_mps))
                self.soc = max(0.0, self.soc - draw_w * dt / 3600.0 / self.pack_wh * 100.0)
        self._prev_xy = (x, y)
        self._prev_t = sim_t
        self._now = sim_t

        self._cross.append((sim_t, abs(float(cross_track_m))))
        while self._cross and sim_t - self._cross[0][0] > self.quality_window_s:
            self._cross.popleft()

    def on_fall(self, sim_t) -> None:
        self.falls += 1
        self._fall_times.append(float(sim_t))
        while self._fall_times and float(sim_t) - self._fall_times[0] > 600.0:
            self._fall_times.popleft()

    def on_reset(self) -> None:
        self.resets += 1
        self._last_reset_t = self._now

    def on_loop(self, sim_t) -> None:
        self.loops += 1
        if self.soc <= self.swap_below_percent:
            # Swap the pack at the start point.
            self.soc = 100.0
            self.swaps += 1

    # -- derived state -------------------------------------------------------
    def _mode(self, sim_t, mode, reset_needed, patrol_finished) -> str:
        if reset_needed or (
            self._last_reset_t is not None and sim_t - self._last_reset_t <= 2.0
        ):
            return "RECOVERING"
        if patrol_finished:
            return "DONE"
        if mode == "patrol":
            return "PATROL"
        if mode == "teleop":
            return "TELEOP"
        return "IDLE"

    def _faults(self, sim_t, rtf, recent_falls_60s) -> dict:
        fall = any(sim_t - t <= 30.0 for t in self._fall_times)
        repeated = bool(recent_falls_60s > 5)
        slow = rtf is not None and rtf < 0.8
        return {
            "FALL": 1.0 if fall else 0.0,
            "REPEATED_FALLS": 1.0 if repeated else 0.0,
            "SIM_SLOW": 1.0 if slow else 0.0,
        }

    def _quality(self, sim_t) -> float:
        values = [value for t, value in self._cross if sim_t - t <= self.quality_window_s]
        mean_abs = sum(values) / len(values) if values else 0.0
        falls_600 = sum(1 for t in self._fall_times if sim_t - t <= 600.0)
        quality = 100.0 - min(100.0, 100.0 * mean_abs / 0.5) - 20.0 * falls_600
        return max(0.0, min(100.0, quality))

    # -- outputs -------------------------------------------------------------
    def snapshot(
        self,
        *,
        sim_t,
        x,
        y,
        yaw,
        z,
        tilt_deg,
        speed_mps,
        cmd_vx,
        mode,
        reset_needed,
        patrol_finished,
        segment_index,
        progress_percent,
        cross_track_m,
        rtf,
        image_fps,
        recent_falls_60s,
    ):
        """Metric rows as ``(metric_id, extra_labels, value, description)``."""
        sim_t = float(sim_t)
        current_mode = self._mode(sim_t, mode, reset_needed, patrol_finished)
        faults = self._faults(sim_t, rtf, recent_falls_60s)
        quality = self._quality(sim_t)
        battery_note = "Simulated energy model (864 Wh pack, walking draw); not a measurement"

        rows = [
            (
                "robot_pose_x",
                {"frame": "world"},
                x,
                "Simulated (Isaac Sim): base position x/y in the world frame",
            ),
            (
                "robot_pose_y",
                {"frame": "world"},
                y,
                "Simulated (Isaac Sim): base position x/y in the world frame",
            ),
            ("robot_pose_theta", {"frame": "world"}, yaw, "Simulated (Isaac Sim): heading"),
            ("robot_speed_mps", {}, speed_mps, "Simulated: measured base speed"),
        ]
        for candidate in MODES:
            rows.append(
                (
                    "robot_mode",
                    {"mode": candidate},
                    1.0 if candidate == current_mode else 0.0,
                    "Simulated: what the robot is doing",
                )
            )
        rows.append(
            (
                "robot_task_progress_percent",
                {"task": "patrol-warehouse"},
                progress_percent,
                "Simulated: progress along the patrol loop",
            )
        )
        rows.append(
            (
                "robot_task_quality_percent",
                {},
                quality,
                "Simulated: path tracking and falls over the last minute",
            )
        )
        rows.append(("robot_faults_active", {}, sum(faults.values()), ""))
        for name in FAULTS:
            rows.append(("robot_fault_active", {"fault": name}, faults[name], ""))
        rows.append(("robot_battery_soc_percent", {}, self.soc, battery_note))
        rows.append(
            ("robot_battery_voltage_volts", {}, 54.4 + 12.8 * self.soc / 100.0, battery_note)
        )
        rows.append(("robot_battery_charging", {}, 0.0, ""))
        rows.extend(
            [
                ("robot_falls_total", {}, self.falls, ""),
                ("robot_resets_total", {}, self.resets, ""),
                ("robot_battery_swaps_total", {}, self.swaps, ""),
                ("robot_distance_travelled_meters_total", {}, self.distance_m, ""),
                ("robot_route_loops_total", {}, self.loops, ""),
                ("robot_waypoint_index", {}, segment_index, ""),
                (
                    "robot_tracking_error_meters",
                    {},
                    cross_track_m,
                    "Distance from the planned path",
                ),
                ("robot_base_height_meters", {}, z, "Fall below 0.6 m"),
                ("robot_base_tilt_degrees", {}, tilt_deg, "Fall above 45 degrees"),
                ("robot_cmd_speed_mps", {}, cmd_vx, "Commanded forward speed"),
            ]
        )
        if rtf is not None:
            rows.append(
                (
                    "robot_sim_real_time_factor",
                    {},
                    rtf,
                    "Sim seconds per wall second (1.0 = real time)",
                )
            )
        rows.append(
            (
                "robot_sim_image_fps",
                {},
                image_fps,
                "Head camera frames published per second",
            )
        )
        return rows

    def document(self, rows, labels: dict, name: str = "SimHumanoid") -> bytes:
        """The compact JSON bytes of a ``teknoir.org/v1`` Metrics document."""
        for key in labels:
            if str(key) in RESERVED_LABELS:
                raise ValueError(f"reserved label name: {key}")
        identity = {
            str(key): str(value)
            for key, value in labels.items()
            if value is not None and str(value) != ""
        }

        metrics = []
        for metric_id, extra_labels, value, description in rows:
            if not METRIC_ID_RE.match(metric_id):
                raise ValueError(f"invalid metric id: {metric_id!r}")
            merged = dict(identity)
            for key, extra_value in extra_labels.items():
                if str(key) in RESERVED_LABELS:
                    raise ValueError(f"reserved label name: {key}")
                merged[str(key)] = str(extra_value)
            metrics.append(
                {
                    "metricId": metric_id,
                    "description": description,
                    "labels": {
                        key: LABEL_VALUE_INVALID_RE.sub("_", label_value)
                        for key, label_value in merged.items()
                    },
                    "value": round(float(value), 4),
                }
            )

        document = {
            "apiVersion": "teknoir.org/v1",
            "kind": "Metrics",
            "metadata": {"name": name},
            "spec": {"metrics": metrics},
        }
        return json.dumps(document, separators=(",", ":")).encode("utf-8")

"""Pure logic for the ROS 2 -> Teknoir metrics bridge.

Python stdlib plus numpy and PyYAML; no rclpy, so every function here is unit
testable on a host without ROS.  The ROS node in :mod:`ros_metrics_bridge.node`
feeds these helpers from message callbacks.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

DATA_STALE = "DATA_STALE"
MODES = ("DRIVING", "STOPPED", "IDLE")

# At or above this speed the robot is DRIVING, below it STOPPED.
DRIVING_SPEED_MPS = 0.3
# A bag stamp this much earlier than the highest stamp seen means a loop.
LOOP_BACK_SECONDS = 1.0
# Ignore late stragglers from the previous loop for this many wall seconds.
LOOP_COOLDOWN_SECONDS = 2.0
# Wall-time gaps longer than this are stalls, not travel.
MAX_DISTANCE_DT = 2.0
EARTH_RADIUS_M = 6378137.0

# ROS PointField datatypes (sensor_msgs/msg/PointField).
_FLOAT32 = 7
_POINT_DTYPES = {
    1: "i1",  # INT8
    2: "u1",  # UINT8
    3: "i2",  # INT16
    4: "u2",  # UINT16
    5: "i4",  # INT32
    6: "u4",  # UINT32
    7: "f4",  # FLOAT32
    8: "f8",  # FLOAT64
}


# -----------------------------------------------------------------------------
# Geometry
# -----------------------------------------------------------------------------
def quat_xyzw_to_rpy(
    x: float, y: float, z: float, w: float
) -> tuple[float, float, float]:
    """Roll and pitch in degrees and yaw in radians from a ROS quaternion.

    ``(x, y, z, w)`` is the field order of ``geometry_msgs/Quaternion``.  A
    zero-norm quaternion returns ``(0.0, 0.0, 0.0)`` instead of raising.
    """
    x, y, z, w = float(x), float(y), float(z), float(w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0
    x, y, z, w = x / norm, y / norm, z / norm, w / norm

    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = 2.0 * (w * y - z * x)
    sin_pitch = max(-1.0, min(1.0, sin_pitch))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), yaw


def gps_to_enu(
    lat_deg: float, lon_deg: float, origin_lat_deg: float, origin_lon_deg: float
) -> tuple[float, float]:
    """Local East/North metres of a fix relative to an origin (flat earth)."""
    lat = float(lat_deg)
    lon = float(lon_deg)
    lat0 = float(origin_lat_deg)
    lon0 = float(origin_lon_deg)
    east = math.radians(lon - lon0) * math.cos(math.radians(lat0)) * EARTH_RADIUS_M
    north = math.radians(lat - lat0) * EARTH_RADIUS_M
    return east, north


def load_bag_metadata(bag_dir) -> tuple[float, float] | None:
    """(start seconds since epoch, duration seconds) from ``metadata.yaml``.

    Returns None when the file is missing, unreadable, lacks the rosbag2 keys
    or reports a zero duration.  ``bag_dir`` is a rosbag2 directory.
    """
    path = Path(bag_dir) / "metadata.yaml"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return None
    try:
        metadata = yaml.safe_load(text)
    except yaml.YAMLError:
        return None
    if not isinstance(metadata, dict):
        return None
    info = metadata.get("rosbag2_bagfile_information")
    if not isinstance(info, dict):
        return None
    try:
        start_ns = info["starting_time"]["nanoseconds_since_epoch"]
        duration_ns = info["duration"]["nanoseconds"]
        start = float(start_ns) / 1e9
        duration = float(duration_ns) / 1e9
    except (KeyError, TypeError, ValueError):
        return None
    if not (math.isfinite(start) and math.isfinite(duration)) or duration <= 0.0:
        return None
    return start, duration


def parse_rate_topics(entries) -> list[tuple[str, str]]:
    """``["left=/a/camera_info", ...]`` -> ``[("left", "/a/camera_info")]``.

    Empty strings are skipped; a malformed entry (no ``=`` or an empty side)
    raises ValueError.
    """
    parsed: list[tuple[str, str]] = []
    for entry in entries or []:
        if not isinstance(entry, str):
            raise ValueError(f"rate topic entry must be a string, got {entry!r}")
        text = entry.strip()
        if not text:
            continue
        if "=" not in text:
            raise ValueError(f"rate topic entry must be name=topic, got {entry!r}")
        name, topic = text.split("=", 1)
        name, topic = name.strip(), topic.strip()
        if not name or not topic:
            raise ValueError(f"rate topic entry must be name=topic, got {entry!r}")
        parsed.append((name, topic))
    return parsed


# -----------------------------------------------------------------------------
# PointCloud2
# -----------------------------------------------------------------------------
def lidar_nearest_ahead(
    data,
    width: int,
    height: int,
    point_step: int,
    fields: list[tuple[str, int, int]],
    is_bigendian: bool = False,
    x_min: float = 3.0,
    x_max: float = 60.0,
    y_half: float = 1.0,
    z_min: float = -1.3,
    z_max: float = 1.5,
) -> float | None:
    """Nearest return in a corridor straight ahead, in metres.

    ``fields`` is ``[(name, offset, datatype), ...]`` from the PointCloud2
    message (FLOAT32 is datatype 7).  A numpy structured view honours the
    message's real ``point_step`` and byte order, so an 18-byte Velodyne point
    works as well as a 32-byte one.  ``x_min`` defaults to 3 m so the ego
    vehicle's own hood is never reported.

    Returns the smallest x inside ``x_min < x < x_max``, ``abs(y) < y_half``
    and ``z_min < z < z_max``, or None when nothing matches or the input is
    invalid (short buffer, missing x/y/z, bad geometry).
    """
    try:
        width = int(width)
        height = int(height)
        point_step = int(point_step)
    except (TypeError, ValueError):
        return None
    if width <= 0 or height <= 0 or point_step <= 0:
        return None

    names = []
    formats = []
    offsets = []
    for name, offset, datatype in fields:
        dtype_code = _POINT_DTYPES.get(int(datatype))
        if dtype_code is None:
            return None
        names.append(str(name))
        formats.append((">" if is_bigendian else "<") + dtype_code)
        offsets.append(int(offset))
    if not {"x", "y", "z"} <= set(names):
        return None
    if len(set(names)) != len(names):
        return None

    count = width * height
    if len(data) < point_step * count:
        return None

    dtype = np.dtype(
        {"names": names, "formats": formats, "offsets": offsets, "itemsize": point_step}
    )
    try:
        points = np.frombuffer(data, dtype=dtype, count=count)
    except (TypeError, ValueError):
        return None

    x = points["x"]
    y = points["y"]
    z = points["z"]
    finite = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    corridor = (
        (x > x_min)
        & (x < x_max)
        & (np.abs(y) < y_half)
        & (z > z_min)
        & (z < z_max)
    )
    selected = x[finite & corridor]
    if selected.size == 0:
        return None
    return float(np.min(selected))


# -----------------------------------------------------------------------------
# Metrics state
# -----------------------------------------------------------------------------
class RosMetricsState:
    """Aggregates ROS samples into the platform's ``robot_*`` rows.

    Every ``on_*`` method takes the message's bag stamp (seconds) and a wall
    clock reading.  ``snapshot`` returns ``(metric_id, extra_labels, value,
    description)`` tuples and resets the interval counters.

    Only series whose source has produced data are emitted, plus always
    ``robot_mode``, ``robot_faults_active`` and
    ``robot_fault_active{fault="DATA_STALE"}``.
    """

    def __init__(
        self,
        *,
        stale_after: float = 3.0,
        started_at: float | None = None,
        bag_metadata: tuple[float, float] | None = None,
        task: str = "",
        bag_configured: bool = False,
        speed: bool = False,
        fix: bool = False,
        imu: bool = False,
        pointcloud: bool = False,
        rate_names=(),
    ) -> None:
        self.stale_after = float(stale_after)
        if self.stale_after < 0:
            raise ValueError("stale_after must be >= 0")
        self.bag_metadata = bag_metadata
        self.task = str(task)
        self.bag_configured = bool(bag_configured)
        self._started_at = None if started_at is None else float(started_at)

        self.configured_topics: list[str] = []
        for key, enabled in (
            ("speed", speed),
            ("fix", fix),
            ("imu", imu),
            ("pointcloud", pointcloud),
        ):
            if enabled:
                self.configured_topics.append(key)
        self._rate_names: list[str] = []
        for name in rate_names:
            name = str(name)
            if not name:
                raise ValueError("rate topic name must not be empty")
            self._rate_names.append(name)
            self.configured_topics.append(f"rate:{name}")
        if len(set(self.configured_topics)) != len(self.configured_topics):
            raise ValueError("duplicate configured topic")

        self._last_wall: dict[str, float] = {}
        self._max_stamp: float | None = None
        self._last_loop_wall: float | None = None
        self._replay_loops = 0

        self._speed: float | None = None
        self._speed_wall: float | None = None
        self._distance_m = 0.0

        self._origin: tuple[float, float] | None = None
        self._pose_x: float | None = None
        self._pose_y: float | None = None
        self._fix_seen = False
        self._gps_lat: float | None = None
        self._gps_lon: float | None = None
        self._gps_alt: float | None = None

        self._imu_seen = False
        self._yaw: float | None = None
        self._pitch_deg: float | None = None
        self._roll_deg: float | None = None
        self._yaw_rate: float | None = None

        self._pc_seen = False
        self._pc_points: int | None = None
        self._pc_nearest: float | None = None
        self._pc_count = 0

        self._rtf: float | None = None
        self._rtf_prev: tuple[float, float] | None = None

        self._rate_counts: dict[str, int] = {name: 0 for name in self._rate_names}
        self._rate_seen: set[str] = set()
        self._counter_wall = self._started_at

    # -- properties ----------------------------------------------------------
    @property
    def replay_loops(self) -> int:
        return self._replay_loops

    @property
    def distance_m(self) -> float:
        return self._distance_m

    @property
    def real_time_factor(self) -> float | None:
        return self._rtf

    # -- inputs --------------------------------------------------------------
    def on_speed(self, stamp_s, now_s, vx, vy, vz) -> None:
        now, straggler = self._observe(stamp_s, now_s)
        self._last_wall["speed"] = now
        if straggler:
            return
        speed = math.hypot(float(vx), float(vy))
        if self._speed_wall is not None:
            dt = now - self._speed_wall
            if 0.0 < dt <= MAX_DISTANCE_DT:
                self._distance_m += speed * dt
        self._speed = speed
        self._speed_wall = now

    def on_fix(self, stamp_s, now_s, lat, lon, alt) -> None:
        lat, lon, alt = float(lat), float(lon), float(alt)
        if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt)):
            return
        now, straggler = self._observe(stamp_s, now_s)
        self._last_wall["fix"] = now
        if straggler:
            return
        if self._origin is None:
            # First fix of a loop: the ENU frame starts here.
            self._origin = (lat, lon)
        self._pose_x, self._pose_y = gps_to_enu(
            lat, lon, self._origin[0], self._origin[1]
        )
        self._gps_lat, self._gps_lon, self._gps_alt = lat, lon, alt
        self._fix_seen = True

    def on_imu(self, stamp_s, now_s, qx, qy, qz, qw, wz) -> None:
        now, straggler = self._observe(stamp_s, now_s)
        self._last_wall["imu"] = now
        if straggler:
            return
        self._roll_deg, self._pitch_deg, self._yaw = quat_xyzw_to_rpy(
            qx, qy, qz, qw
        )
        self._yaw_rate = float(wz)
        self._imu_seen = True

    def on_pointcloud(
        self,
        stamp_s,
        now_s,
        n_points,
        nearest_m,
        *,
        nearest_computed: bool = False,
    ) -> None:
        now, straggler = self._observe(stamp_s, now_s)
        self._last_wall["pointcloud"] = now
        if straggler:
            return
        if n_points is not None:
            self._pc_points = int(n_points)
        if nearest_m is not None:
            self._pc_nearest = float(nearest_m)
        elif nearest_computed:
            self._pc_nearest = None
        self._pc_seen = True
        self._pc_count += 1

    def on_rate_topic(self, name, now_s) -> None:
        name = str(name)
        if name not in self._rate_counts:
            return
        now = self._ensure_started(float(now_s))
        self._rate_counts[name] += 1
        self._rate_seen.add(name)
        self._last_wall[f"rate:{name}"] = now

    # -- internals -----------------------------------------------------------
    def _ensure_started(self, now: float) -> float:
        now = float(now)
        if self._started_at is None:
            self._started_at = now
        if self._counter_wall is None:
            self._counter_wall = now
        return now

    def _observe(self, stamp_s, now_s) -> tuple[float, bool]:
        now = float(now_s)
        self._ensure_started(now)
        stamp = float(stamp_s)

        if (
            self._last_loop_wall is not None
            and now - self._last_loop_wall < LOOP_COOLDOWN_SECONDS
            and self._max_stamp is not None
            and stamp > self._max_stamp + LOOP_BACK_SECONDS
        ):
            # Straggler from the end of the previous loop arriving slightly
            # after another topic wrapped to the start of the new loop.
            return now, True

        if self._max_stamp is not None and stamp < self._max_stamp - LOOP_BACK_SECONDS:
            # The bag jumped back to its start: new loop, new ENU origin, and
            # a fresh RTF sample pair (a negative delta would be nonsense).
            self._replay_loops += 1
            self._origin = None
            self._rtf_prev = None
            self._max_stamp = stamp
            self._last_loop_wall = now
        elif self._max_stamp is None or stamp > self._max_stamp:
            self._max_stamp = stamp
        return now, False

    def _mode(self, now: float) -> str:
        if (
            self._speed is None
            or self._speed_wall is None
            or now - self._speed_wall > self.stale_after
        ):
            return "IDLE"
        return "DRIVING" if self._speed >= DRIVING_SPEED_MPS else "STOPPED"

    def _data_stale(self, now: float) -> bool:
        for key in self.configured_topics:
            seen = self._last_wall.get(key)
            if seen is None:
                if now - self._started_at > self.stale_after:
                    return True
            elif now - seen > self.stale_after:
                return True
        return False

    def _progress(self) -> float | None:
        if self.bag_metadata is None or not self.task or self._max_stamp is None:
            return None
        start_s, duration_s = self.bag_metadata
        if duration_s <= 0:
            return None
        percent = 100.0 * (self._max_stamp - start_s) / duration_s
        return max(0.0, min(100.0, percent))

    def _update_rtf(self, now: float) -> None:
        """Bag seconds per wall second over the last publish interval.

        Measured from the highest bag stamp, so interleaved topics with
        slightly different stamps cannot distort it.  A loop back inside the
        interval leaves the previous value and re-seeds the sample.
        """
        if not self.bag_configured or self._max_stamp is None:
            return
        if self._rtf_prev is not None:
            prev_stamp, prev_wall = self._rtf_prev
            d_stamp = self._max_stamp - prev_stamp
            d_wall = now - prev_wall
            if d_stamp > 0.0 and d_wall > 0.0:
                self._rtf = d_stamp / d_wall
        self._rtf_prev = (self._max_stamp, now)

    # -- output --------------------------------------------------------------
    def snapshot(self, now_s) -> list[tuple[str, dict, float, str]]:
        """Metric rows for the current state; resets interval counters."""
        now = float(now_s)
        self._ensure_started(now)
        self._update_rtf(now)
        interval = max(0.0, now - self._counter_wall)

        stale = self._data_stale(now)
        mode = self._mode(now)

        rows: list[tuple[str, dict, float, str]] = []
        if self._speed is not None:
            rows.append(
                ("robot_speed_mps", {}, self._speed, "Speed from the velocity topic")
            )
        for candidate in MODES:
            rows.append(
                (
                    "robot_mode",
                    {"mode": candidate},
                    1.0 if candidate == mode else 0.0,
                    "What the robot is doing",
                )
            )
        progress = self._progress()
        if progress is not None:
            rows.append(
                (
                    "robot_task_progress_percent",
                    {"task": self.task},
                    progress,
                    "Progress of the replayed bag",
                )
            )
        if self._fix_seen:
            rows.append(
                (
                    "robot_pose_x",
                    {"frame": "enu-start"},
                    self._pose_x,
                    "Metres east of the replay start",
                )
            )
            rows.append(
                (
                    "robot_pose_y",
                    {"frame": "enu-start"},
                    self._pose_y,
                    "Metres north of the replay start",
                )
            )
        if self._imu_seen:
            rows.append(
                (
                    "robot_pose_theta",
                    {"frame": "enu-start"},
                    self._yaw,
                    "Heading from the IMU, radians",
                )
            )
        rows.append(
            ("robot_faults_active", {}, 1.0 if stale else 0.0, "Count of active faults")
        )
        rows.append(
            (
                "robot_fault_active",
                {"fault": DATA_STALE},
                1.0 if stale else 0.0,
                "No message on a configured topic",
            )
        )
        if self._imu_seen:
            rows.append(
                ("sensor_imu_yaw_rad", {}, self._yaw, "IMU heading, radians")
            )
        if self._speed is not None:
            rows.append(
                (
                    "robot_distance_travelled_meters_total",
                    {},
                    self._distance_m,
                    "Distance integrated over wall time",
                )
            )
        if self.bag_configured:
            rows.append(
                (
                    "robot_replay_loops_total",
                    {},
                    float(self._replay_loops),
                    "Times the bag stamps jumped back",
                )
            )
            if stale:
                self._rtf = None
                self._rtf_prev = None
            elif self._rtf is not None:
                rows.append(
                    (
                        "robot_replay_real_time_factor",
                        {},
                        self._rtf,
                        "Bag seconds per wall second (1.0 = real time)",
                    )
                )
        if self._imu_seen:
            rows.append(
                ("robot_yaw_rate_rps", {}, self._yaw_rate, "Angular velocity about z")
            )
            rows.append(
                ("robot_pitch_degrees", {}, self._pitch_deg, "Pitch from the IMU, degrees")
            )
            rows.append(
                ("robot_roll_degrees", {}, self._roll_deg, "Roll from the IMU, degrees")
            )
        if self._fix_seen:
            rows.append(
                ("robot_gps_altitude_meters", {}, self._gps_alt, "GPS altitude, metres")
            )
            rows.append(
                ("robot_gps_latitude_degrees", {}, self._gps_lat, "GPS latitude, degrees")
            )
            rows.append(
                ("robot_gps_longitude_degrees", {}, self._gps_lon, "GPS longitude, degrees")
            )
        for name in self._rate_names:
            count = self._rate_counts[name]
            self._rate_counts[name] = 0
            if name not in self._rate_seen:
                continue
            fps = count / interval if interval > 0.0 else 0.0
            rows.append(
                (
                    "robot_camera_fps",
                    {"camera": name},
                    fps,
                    "Message rate of the configured topic",
                )
            )
        if self._pc_seen:
            rows.append(
                (
                    "robot_lidar_scan_fps",
                    {},
                    self._pc_count / interval if interval > 0.0 else 0.0,
                    "PointCloud2 sweep rate",
                )
            )
            if self._pc_points is not None:
                rows.append(
                    (
                        "robot_lidar_points",
                        {},
                        float(self._pc_points),
                        "Points in the latest LiDAR sweep",
                    )
                )
            if self._pc_nearest is not None:
                rows.append(
                    (
                        "robot_lidar_nearest_ahead_meters",
                        {},
                        self._pc_nearest,
                        "Nearest return in a 2 m corridor ahead",
                    )
                )
        self._pc_count = 0
        self._counter_wall = now
        return rows

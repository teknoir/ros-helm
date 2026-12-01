"""Fixed scene cameras declared in a route file (static surveillance views).

Standard library only (math, re, dataclasses): this module is imported by
``path_follower.py``/``warehouse_humanoid_ros2_teleop.py`` inside Isaac Sim and
unit-tested on hosts where neither Isaac Sim nor ROS exists.

The camera pose follows Isaac Sim's ``Camera.set_world_pose(..., camera_axes="world")``
convention: +X forward, +Y left, +Z up. ``pitch_deg`` is positive looking down.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass

_NAME_PATTERN = r"[a-z][a-z0-9_]{0,31}"
_NAME_RE = re.compile(_NAME_PATTERN)
# ROS 2 topic name: absolute, and no token may be empty or start with a digit. Used with fullmatch
# (re.match + "$" would also accept a trailing newline).
_TOPIC_RE = re.compile(r"(/[A-Za-z_][A-Za-z0-9_]*)+")

_KNOWN_FIELDS = frozenset(
    (
        "name",
        "x",
        "y",
        "z",
        "yaw_deg",
        "pitch_deg",
        "fov_deg",
        "topic",
        "frame_id",
        "width",
        "height",
        "publish_hz",
    )
)


@dataclass(frozen=True)
class SceneCamera:
    name: str  # ROS topic-safe: no '-'
    x: float
    y: float
    z: float
    yaw_deg: float = 0.0  # 0 = looks along +X, 90 = along +Y (counter-clockwise)
    pitch_deg: float = 20.0  # positive looks down; range [-89, 89]
    fov_deg: float = 90.0  # horizontal field of view; range [20, 150]
    topic: str = ""  # default f"/scene/{name}/image/compressed"
    frame_id: str = ""  # default f"{name}_optical"
    width: int | None = None  # None = use the script's --width
    height: int | None = None  # None = use the script's --height
    publish_hz: float | None = None  # None = use the script's --publish-hz


def _is_number(value) -> bool:
    """Same rule as path_follower._is_number (kept local: no circular import)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _is_finite_number(value) -> bool:
    return _is_number(value) and math.isfinite(float(value))


def _normalise_yaw_deg(yaw_deg: float) -> float:
    """Yaw in (-180, 180]: 190 -> -170, -180 -> 180."""
    value = math.fmod(float(yaw_deg), 360.0)
    if value <= -180.0:
        value += 360.0
    elif value > 180.0:
        value -= 360.0
    return value


def parse_scene_cameras(raw, source: str) -> list[SceneCamera]:
    """Validate the route file's ``cameras`` value into :class:`SceneCamera` list."""
    if raw is None:
        return []
    if not isinstance(raw, list):
        raise ValueError(f"{source}: 'cameras' must be a list, got {type(raw).__name__}")

    cameras = []
    seen_names = set()
    seen_topics = set()
    for index, entry in enumerate(raw):
        where = f"{source}: cameras[{index}]"
        if not isinstance(entry, dict):
            raise ValueError(
                f"{where} must be a mapping/dict with at least 'name', 'x', 'y', 'z', "
                f"got {type(entry).__name__}"
            )
        unknown = sorted(str(key) for key in entry if key not in _KNOWN_FIELDS)
        if unknown:
            raise ValueError(
                f"{where} has unknown field(s) {', '.join(unknown)}; "
                f"allowed fields: {', '.join(sorted(_KNOWN_FIELDS))}"
            )

        name = entry.get("name")
        if not isinstance(name, str) or not _NAME_RE.fullmatch(name):
            raise ValueError(
                f"{where} 'name' must be a string matching {_NAME_PATTERN}, got {name!r}"
            )
        if name in seen_names:
            raise ValueError(f"{where} 'name' {name!r} duplicates an earlier camera")

        for key in ("x", "y", "z"):
            value = entry.get(key)
            if not _is_finite_number(value):
                raise ValueError(f"{where} '{key}' must be a finite number, got {value!r}")
        if float(entry["z"]) <= 0.0:
            raise ValueError(
                f"{where} 'z' must be > 0 (camera height in meters), got {entry['z']!r}"
            )

        yaw_deg = entry.get("yaw_deg", 0.0)
        if not _is_finite_number(yaw_deg):
            raise ValueError(f"{where} 'yaw_deg' must be a finite number, got {yaw_deg!r}")

        pitch_deg = entry.get("pitch_deg", 20.0)
        if not _is_finite_number(pitch_deg) or not (-89.0 <= float(pitch_deg) <= 89.0):
            raise ValueError(
                f"{where} 'pitch_deg' must be a number in [-89, 89], got {pitch_deg!r}"
            )

        fov_deg = entry.get("fov_deg", 90.0)
        if not _is_finite_number(fov_deg) or not (20.0 <= float(fov_deg) <= 150.0):
            raise ValueError(
                f"{where} 'fov_deg' must be a number in [20, 150], got {fov_deg!r}"
            )

        topic = entry.get("topic")
        if topic is None:
            topic = f"/scene/{name}/image/compressed"
        elif not isinstance(topic, str) or not _TOPIC_RE.fullmatch(topic):
            raise ValueError(
                f"{where} 'topic' must be an absolute ROS topic using only "
                f"[A-Za-z0-9_/], with no '//', no trailing '/' and no token "
                f"starting with a digit, got {topic!r}"
            )
        if topic in seen_topics:
            raise ValueError(f"{where} 'topic' {topic!r} duplicates an earlier camera")

        frame_id = entry.get("frame_id")
        if frame_id is None:
            frame_id = f"{name}_optical"
        elif not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError(
                f"{where} 'frame_id' must be a non-empty string, got {frame_id!r}"
            )

        width = entry.get("width")
        if width is not None and (
            not isinstance(width, int) or isinstance(width, bool) or not 64 <= width <= 3840
        ):
            raise ValueError(
                f"{where} 'width' must be an integer in [64, 3840], got {width!r}"
            )

        height = entry.get("height")
        if height is not None and (
            not isinstance(height, int) or isinstance(height, bool) or not 64 <= height <= 2160
        ):
            raise ValueError(
                f"{where} 'height' must be an integer in [64, 2160], got {height!r}"
            )

        publish_hz = entry.get("publish_hz")
        if publish_hz is not None and (
            not _is_finite_number(publish_hz) or not (0.0 < float(publish_hz) <= 30.0)
        ):
            raise ValueError(
                f"{where} 'publish_hz' must be a number in (0, 30], got {publish_hz!r}"
            )

        seen_names.add(name)
        seen_topics.add(topic)
        cameras.append(
            SceneCamera(
                name=name,
                x=float(entry["x"]),
                y=float(entry["y"]),
                z=float(entry["z"]),
                yaw_deg=_normalise_yaw_deg(float(yaw_deg)),
                pitch_deg=float(pitch_deg),
                fov_deg=float(fov_deg),
                topic=topic,
                frame_id=frame_id,
                width=width,
                height=height,
                publish_hz=None if publish_hz is None else float(publish_hz),
            )
        )

    return cameras


def camera_orientation_wxyz(
    yaw_deg: float, pitch_deg: float
) -> tuple[float, float, float, float]:
    """(w, x, y, z) for ``Camera.set_world_pose(..., camera_axes="world")``.

    ``Rz(yaw) * Ry(pitch)``: yaw first, then pitch about the camera's own +Y, so
    positive pitch turns +X toward -Z (looks down). Hamilton product of the two
    half-angle quaternions; no roll component.
    """
    half_yaw = math.radians(float(yaw_deg)) / 2.0
    half_pitch = math.radians(float(pitch_deg)) / 2.0
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    # Hamilton product of Rz(yaw) = (cy, 0, 0, sy) and Ry(pitch) = (cp, 0, sp, 0).
    return (cy * cp, -sy * sp, cy * sp, sy * cp)


def forward_vector(yaw_deg: float, pitch_deg: float) -> tuple[float, float, float]:
    """Camera look direction in world coordinates."""
    yaw = math.radians(float(yaw_deg))
    pitch = math.radians(float(pitch_deg))
    return (
        math.cos(pitch) * math.cos(yaw),
        math.cos(pitch) * math.sin(yaw),
        -math.sin(pitch),
    )


def focal_length_mm(fov_deg: float, horizontal_aperture_mm: float = 36.0) -> float:
    """Focal length for a horizontal FOV on a given sensor width (head camera formula)."""
    return (float(horizontal_aperture_mm) / 2.0) / math.tan(math.radians(float(fov_deg)) / 2.0)

"""Route loading and pure-pursuit path following for the humanoid patrol mode.

Standard library only (json, math, dataclasses): unit-tested without Isaac Sim.
PyYAML is used when available; if it cannot be imported the route file must be
JSON (JSON is a subset of YAML, so YAML files that are also valid JSON work).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

from scene_cameras import SceneCamera, parse_scene_cameras

# Characters verified to exist in the Isaac Sim 5.1 asset pack under
# /Isaac/People/Characters/<name>/<name>.usd
ALLOWED_CHARACTERS = (
    "male_adult_construction_05_new",
    "F_Business_02",
    "female_adult_police_01_new",
    "male_adult_construction_01_new",
    "M_Medical_01",
)


@dataclass
class Person:
    name: str
    x: float
    y: float
    yaw_deg: float = 0.0


@dataclass
class Route:
    frame: str = "world"
    loop: bool = False
    speed: float = 0.7
    waypoints: list = field(default_factory=list)  # [(x, y), ...]
    people: list = field(default_factory=list)  # [Person, ...]
    cameras: list = field(default_factory=list)  # [SceneCamera, ...]


def _is_number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _wrap_to_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def load_route(path) -> Route:
    """Load and validate a route file (YAML, or JSON when PyYAML is missing)."""
    with open(path, "r", encoding="utf-8") as handle:
        text = handle.read()

    try:
        import yaml  # type: ignore
    except Exception:
        yaml = None

    if yaml is not None:
        try:
            data = yaml.safe_load(text)
        except Exception as exc:
            raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    else:
        try:
            data = json.loads(text)
        except Exception as exc:
            raise ValueError(
                f"{path}: PyYAML is not available and the file is not valid JSON: {exc}"
            ) from exc

    return route_from_dict(data, source=str(path))


def route_from_dict(data, source: str = "<route>") -> Route:
    """Validate a parsed route mapping and return a :class:`Route`."""
    if not isinstance(data, dict):
        raise ValueError(f"{source}: route must be a mapping/dict, got {type(data).__name__}")

    frame = data.get("frame", "world")
    if frame != "world":
        raise ValueError(f"{source}: unsupported frame {frame!r}; only 'world' is supported")

    loop = data.get("loop", False)
    if not isinstance(loop, bool):
        raise ValueError(f"{source}: 'loop' must be true or false, got {loop!r}")

    speed = data.get("speed", 0.7)
    if not _is_number(speed) or not (0.1 <= float(speed) <= 0.8):
        raise ValueError(f"{source}: 'speed' must be a number between 0.1 and 0.8 m/s, got {speed!r}")

    raw_waypoints = data.get("waypoints")
    if not isinstance(raw_waypoints, list) or len(raw_waypoints) < 2:
        raise ValueError(f"{source}: 'waypoints' must be a list with at least 2 points")
    waypoints = []
    for index, waypoint in enumerate(raw_waypoints):
        if not isinstance(waypoint, dict) or "x" not in waypoint or "y" not in waypoint:
            raise ValueError(f"{source}: waypoint {index} must be a mapping with 'x' and 'y'")
        x, y = waypoint["x"], waypoint["y"]
        if not (_is_number(x) and _is_number(y)):
            raise ValueError(f"{source}: waypoint {index} has non-numeric x/y: {waypoint!r}")
        waypoints.append((float(x), float(y)))

    raw_people = data.get("people", [])
    if raw_people is None:
        raw_people = []
    if not isinstance(raw_people, list):
        raise ValueError(f"{source}: 'people' must be a list, got {type(raw_people).__name__}")
    people = []
    for index, person in enumerate(raw_people):
        if not isinstance(person, dict):
            raise ValueError(f"{source}: people[{index}] must be a mapping with 'name', 'x', 'y'")
        name = person.get("name")
        if name not in ALLOWED_CHARACTERS:
            raise ValueError(
                f"{source}: people[{index}] has unknown character {name!r}; "
                f"allowed names: {', '.join(ALLOWED_CHARACTERS)}"
            )
        x, y = person.get("x"), person.get("y")
        if not (_is_number(x) and _is_number(y)):
            raise ValueError(f"{source}: people[{index}] ({name}) has non-numeric x/y: {person!r}")
        yaw_deg = person.get("yaw_deg", 0.0)
        if not _is_number(yaw_deg):
            raise ValueError(f"{source}: people[{index}] ({name}) has a non-numeric yaw_deg: {yaw_deg!r}")
        people.append(Person(name=name, x=float(x), y=float(y), yaw_deg=float(yaw_deg)))

    return Route(
        frame=frame,
        loop=loop,
        speed=float(speed),
        waypoints=waypoints,
        people=people,
        cameras=parse_scene_cameras(data.get("cameras"), source),
    )


def _distance(a, b) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def nearest_waypoint_index(points, x: float, y: float) -> int:
    """Index of the waypoint closest to (x, y); used to rejoin a route after a reset."""
    best_index = 0
    best_distance = float("inf")
    for index, (px, py) in enumerate(points):
        dist = (px - x) * (px - x) + (py - y) * (py - y)
        if dist < best_distance:
            best_distance = dist
            best_index = index
    return best_index


class PurePursuit:
    """Pure-pursuit follower over a 2D polyline of world-frame waypoints.

    The current segment index only ever moves forward (it wraps around for a
    looping path), so the follower never targets a point it has already passed,
    even on a U-shaped route.
    """

    def __init__(
        self,
        lookahead: float = 1.0,
        gain: float = 1.0,
        turn_in_place_deg: float = 45.0,
        reach_radius: float = 0.5,
        speed: float = 0.7,
        wz_max: float = 0.6,
    ):
        self.lookahead = float(lookahead)
        self.gain = float(gain)
        self.turn_in_place_deg = float(turn_in_place_deg)
        self.reach_radius = float(reach_radius)
        self.speed = float(speed)
        self.wz_max = float(wz_max)

        self._points: list[tuple[float, float]] = []
        self._loop = False
        self._seg = 0
        self._done = True

    # -- state ---------------------------------------------------------------
    @property
    def points(self) -> list[tuple[float, float]]:
        return list(self._points)

    @property
    def loop(self) -> bool:
        return self._loop

    @property
    def segment_index(self) -> int:
        return self._seg

    @property
    def done(self) -> bool:
        return self._done

    def set_path(self, points, loop: bool, start_index: int = 0) -> None:
        pts = [(float(x), float(y)) for x, y in points]
        if len(pts) < 2:
            raise ValueError("a path needs at least 2 waypoints")
        self._points = pts
        self._loop = bool(loop)
        self._seg = max(0, min(int(start_index), len(pts) - 1))
        if not self._loop and self._seg > len(pts) - 2:
            self._seg = len(pts) - 2
        self._done = False

    # -- follower ------------------------------------------------------------
    def step(self, x: float, y: float, yaw: float) -> tuple[float, float, bool]:
        """Return (vx, wz, done) for the base pose (x, y, yaw) [m, m, rad]."""
        if not self._points:
            return 0.0, 0.0, True
        if self._done:
            return 0.0, 0.0, True

        x = float(x)
        y = float(y)
        yaw = float(yaw)
        count = len(self._points)

        # Advance past waypoints we have reached (more than one if needed).
        for _ in range(count + 1):
            nxt = self._seg + 1
            if self._loop:
                nxt %= count
            elif nxt >= count:
                self._done = True
                return 0.0, 0.0, True

            wx, wy = self._points[nxt]
            if math.hypot(wx - x, wy - y) > self.reach_radius:
                break
            self._seg = nxt
            if not self._loop and self._seg >= count - 1:
                self._done = True
                return 0.0, 0.0, True

        # Advance while the robot's projection on the current segment is at or
        # past its end (a reset or a Path can leave the robot past the segment
        # the follower is still on). On a non-loop path, passing the last
        # segment's end means the route is complete.
        for _ in range(count + 1):
            seg = self._seg
            if not self._loop and seg >= count - 2:
                if self._past_segment_end(seg, x, y):
                    self._done = True
                    return 0.0, 0.0, True
                break
            if not self._past_segment_end(seg, x, y):
                break
            self._seg = (seg + 1) % count if self._loop else seg + 1

        target_x, target_y = self._lookahead_point(x, y)
        dx, dy = target_x - x, target_y - y
        target_distance = math.hypot(dx, dy)
        if target_distance < 1e-9:
            return 0.0, 0.0, False

        alpha = _wrap_to_pi(math.atan2(dy, dx) - yaw)

        # Too far off heading to walk an arc: turn on the spot.
        if abs(alpha) > math.radians(self.turn_in_place_deg):
            wz = math.copysign(self.wz_max, alpha)
            return 0.0, wz, False

        vx = self.speed * math.cos(alpha)
        if vx < 0.0:
            vx = 0.0

        if not self._loop and self._seg >= count - 2:
            # Ease off approaching the final waypoint (last segment only).
            remaining = _distance((x, y), self._points[-1])
            slow = min(1.0, remaining / (2.0 * self.lookahead))
            vx *= max(0.0, slow)

        wz = self.gain * 2.0 * vx * math.sin(alpha) / self.lookahead
        wz = max(-self.wz_max, min(self.wz_max, wz))
        return vx, wz, False

    def _past_segment_end(self, seg: int, x: float, y: float) -> bool:
        """True when the projection of (x, y) on segment ``seg`` is at/past its end."""
        pts = self._points
        count = len(pts)
        p0 = pts[seg]
        p1 = pts[(seg + 1) % count]
        seg_len = _distance(p0, p1)
        if seg_len < 1e-9:
            return True  # degenerate segment: nothing to drive along
        ux = (p1[0] - p0[0]) / seg_len
        uy = (p1[1] - p0[1]) / seg_len
        along = (x - p0[0]) * ux + (y - p0[1]) * uy
        return along >= seg_len - 1e-6

    def _lookahead_point(self, x: float, y: float) -> tuple[float, float]:
        """Point on the path ``lookahead`` metres ahead of the projection of (x, y)."""
        pts = self._points
        count = len(pts)
        seg = self._seg
        if not self._loop and seg > count - 2:
            seg = count - 2

        p0 = pts[seg]
        p1 = pts[(seg + 1) % count]
        seg_len = _distance(p0, p1)
        if seg_len < 1e-9:
            along = 0.0
        else:
            ux = (p1[0] - p0[0]) / seg_len
            uy = (p1[1] - p0[1]) / seg_len
            along = (x - p0[0]) * ux + (y - p0[1]) * uy
            along = max(0.0, min(seg_len, along))

        remaining = self.lookahead
        index = seg
        along_on_segment = along
        for _ in range(count + 1):
            p0 = pts[index]
            p1 = pts[(index + 1) % count]
            seg_len = _distance(p0, p1)
            left = seg_len - along_on_segment
            if seg_len > 1e-9 and left >= remaining:
                ux = (p1[0] - p0[0]) / seg_len
                uy = (p1[1] - p0[1]) / seg_len
                distance = along_on_segment + remaining
                return p0[0] + ux * distance, p0[1] + uy * distance

            remaining -= max(left, 0.0)
            if not self._loop and index + 1 >= count - 1:
                return pts[-1]
            index = (index + 1) % count if self._loop else index + 1
            along_on_segment = 0.0

        return pts[index % count]

import json
import math
import os
import sys

import pytest

from path_follower import PurePursuit, load_route, nearest_waypoint_index, route_from_dict
from scene_cameras import SceneCamera, forward_vector

ROUTE_DICT = {
    "frame": "world",
    "loop": True,
    "speed": 0.7,
    "waypoints": [{"x": -5.0, "y": -5.0}, {"x": 0.0, "y": -5.0}, {"x": 0.0, "y": 0.0}],
    "people": [
        {"name": "F_Business_02", "x": -2.5, "y": -6.5, "yaw_deg": 90},
        {"name": "M_Medical_01", "x": 1.5, "y": -2.5},
    ],
}


# -- load_route --------------------------------------------------------------
def test_load_route_yaml(tmp_path):
    path = tmp_path / "route.yaml"
    path.write_text(
        """
frame: world
loop: true
speed: 0.7
waypoints:
  - {x: -5.0, y: -5.0}
  - {x: 0.0, y: -5.0}
people:
  - {name: F_Business_02, x: -2.5, y: -6.5, yaw_deg: 90}
"""
    )
    route = load_route(str(path))
    assert route.frame == "world"
    assert route.loop is True
    assert route.speed == pytest.approx(0.7)
    assert route.waypoints == [(-5.0, -5.0), (0.0, -5.0)]
    assert len(route.people) == 1
    assert route.people[0].name == "F_Business_02"
    assert route.people[0].yaw_deg == pytest.approx(90.0)


def test_load_route_json(tmp_path):
    path = tmp_path / "route.json"
    path.write_text(json.dumps(ROUTE_DICT))
    route = load_route(str(path))
    assert route.waypoints[1] == (0.0, -5.0)
    assert route.people[1].yaw_deg == pytest.approx(0.0)  # default


def test_load_route_with_cameras():
    data = json.loads(json.dumps(ROUTE_DICT))
    data["cameras"] = [{"name": "wall", "x": 1.0, "y": 2.0, "z": 3.0}]
    route = route_from_dict(data, source="route")
    assert len(route.cameras) == 1
    assert isinstance(route.cameras[0], SceneCamera)
    assert route.cameras[0].name == "wall"


def test_load_route_without_cameras():
    route = route_from_dict(json.loads(json.dumps(ROUTE_DICT)), source="route")
    assert route.cameras == []


def test_warehouse_patrol_route_has_one_wall_camera():
    path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..",
        "nviros-humanoid",
        "routes",
        "warehouse_patrol.yaml",
    )
    route = load_route(path)
    assert len(route.cameras) == 1
    cam = route.cameras[0]
    assert cam.name == "warehouse_wall"
    fx, _fy, fz = forward_vector(cam.yaw_deg, cam.pitch_deg)
    assert fx < -0.9  # looking mostly towards -X
    assert fz < 0.0  # and down


def test_load_route_json_fallback_without_pyyaml(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "yaml", None)  # makes "import yaml" fail
    json_path = tmp_path / "route.json"
    json_path.write_text(json.dumps(ROUTE_DICT))
    assert load_route(str(json_path)).speed == pytest.approx(0.7)

    yaml_path = tmp_path / "route.yaml"
    yaml_path.write_text("waypoints:\n  - {x: 0, y: 0}\n  - {x: 1, y: 0}\n")
    with pytest.raises(ValueError, match="PyYAML is not available"):
        load_route(str(yaml_path))


@pytest.mark.parametrize(
    "mutate",
    [
        lambda d: d.update(waypoints=[{"x": 0.0, "y": 0.0}]),
        lambda d: d.update(speed=0.95),
        lambda d: d.update(speed=0.05),
        lambda d: d.update(waypoints=[{"x": "left", "y": 1.0}, {"x": 1.0, "y": 1.0}]),
        lambda d: d.update(people=[{"name": "unknown_person", "x": 0.0, "y": 0.0}]),
        lambda d: d.update(frame="map"),
        lambda d: d.update(loop="yes"),
    ],
)
def test_load_route_invalid(tmp_path, mutate):
    data = json.loads(json.dumps(ROUTE_DICT))
    mutate(data)
    path = tmp_path / "route.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_route(str(path))


# -- PurePursuit -------------------------------------------------------------
def make_follower(**kwargs):
    defaults = dict(lookahead=1.0, gain=1.0, turn_in_place_deg=45.0, reach_radius=0.5, speed=0.7, wz_max=0.6)
    defaults.update(kwargs)
    return PurePursuit(**defaults)


def test_straight_line():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (10.0, 0.0)], loop=False)
    vx, wz, done = follower.step(0.0, 0.0, 0.0)
    assert done is False
    assert vx == pytest.approx(0.7)
    assert wz == pytest.approx(0.0, abs=1e-9)


def test_slows_near_final_waypoint():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (10.0, 0.0)], loop=False)
    vx, _wz, done = follower.step(9.0, 0.0, 0.0)
    assert done is False
    assert vx == pytest.approx(0.35)  # remaining 1 m with 2 * lookahead ahead


def test_turn_in_place_above_threshold():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (10.0, 0.0)], loop=False)
    vx, wz, done = follower.step(0.0, 0.0, math.pi / 2.0)
    assert done is False
    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(-0.6)

    vx, wz, _ = follower.step(0.0, 0.0, -math.pi / 2.0)
    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(0.6)


def test_small_heading_error_steers_gently():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (10.0, 0.0)], loop=False)
    vx, wz, _ = follower.step(0.0, 0.0, math.radians(-10.0))
    assert vx > 0.0
    assert wz > 0.0
    assert wz < follower.wz_max


def test_waypoint_advance_and_loop_wrap():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    follower = make_follower(lookahead=0.5, reach_radius=0.5)
    follower.set_path(path, loop=True)

    follower.step(0.0, 0.0, 0.0)
    assert follower.segment_index == 0

    follower.step(1.0, 0.0, 0.0)
    assert follower.segment_index == 1

    follower.step(1.0, 1.0, math.pi / 2.0)
    assert follower.segment_index == 2

    follower.step(0.0, 1.0, math.pi)
    assert follower.segment_index == 3

    _vx, _wz, done = follower.step(0.0, 0.0, 0.0)
    assert follower.segment_index == 0  # wrapped back to the first waypoint
    assert done is False


def test_non_loop_done_at_end():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (1.0, 0.0)], loop=False)
    vx, wz, done = follower.step(0.8, 0.0, 0.0)
    assert done is True
    assert (vx, wz) == (0.0, 0.0)
    # done is sticky
    assert follower.step(0.0, 0.0, 0.0) == (0.0, 0.0, True)


def test_u_shape_never_targets_backwards():
    path = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)]
    follower = make_follower(lookahead=1.0, reach_radius=0.5)
    follower.set_path(path, loop=False)

    indices = []
    vx, wz, done = follower.step(0.0, 0.0, 0.0)
    indices.append(follower.segment_index)
    assert done is False and vx > 0.0 and abs(wz) < 1e-6

    vx, _wz, done = follower.step(4.0, 0.0, 0.0)
    indices.append(follower.segment_index)
    assert done is False and vx > 0.0  # lookahead point is (5, 0), still ahead

    follower.step(4.8, 0.0, math.pi / 2.0)
    indices.append(follower.segment_index)
    assert follower.segment_index == 1

    follower.step(5.0, 4.8, math.pi / 2.0)
    indices.append(follower.segment_index)
    assert follower.segment_index == 2

    # Robot teleported back near the start: the follower must not return to
    # segment 0, it keeps targeting the end of the path.
    vx, wz, done = follower.step(2.0, 0.0, 0.0)
    indices.append(follower.segment_index)
    assert follower.segment_index == 2
    assert done is False
    assert vx == pytest.approx(0.0)
    assert wz == pytest.approx(0.6)  # turn in place toward (1, 5)

    assert indices == sorted(indices)  # segment index never decreases


def test_passed_segment_end_advances_to_next_segment():
    # The robot starts beyond the end of segment 0: the follower must advance to
    # segment 1 (and, once turned, walk) instead of steering back toward (5, 0).
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)], loop=False)

    x, y, yaw = 7.0, 2.0, math.pi / 2.0
    dt = 0.05
    vx = 0.0
    for _ in range(400):
        vx, wz, done = follower.step(x, y, yaw)
        assert done is False
        assert follower.segment_index == 1
        yaw += wz * dt
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        if vx > 0.1 and abs(wz) < follower.wz_max:
            break

    assert follower.segment_index == 1
    assert vx > 0.0  # walking, not a pure spin


def test_no_slowdown_before_the_last_segment():
    # Backtracking path: the end point coincides with the start, so a slowdown
    # keyed on the distance to the final point would hold the robot still on
    # segment 0. It only applies on the last segment.
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (5.0, 0.0), (0.0, 0.0)], loop=False)
    vx, _wz, done = follower.step(0.0, 0.0, 0.0)
    assert done is False
    assert vx > 0.0


def test_nearest_waypoint_index():
    points = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)]
    assert nearest_waypoint_index(points, 4.8, 0.1) == 1
    assert nearest_waypoint_index(points, -0.2, 4.9) == 3
    assert nearest_waypoint_index(points, 4.0, 4.0) == 2


def test_set_path_start_index_is_clamped():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)], loop=False, start_index=99)
    assert follower.segment_index == 1  # last segment for a non-looping path
    with pytest.raises(ValueError):
        follower.set_path([(0.0, 0.0)], loop=False)

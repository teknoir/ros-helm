import math

import pytest

from scene_cameras import (
    SceneCamera,
    camera_orientation_wxyz,
    focal_length_mm,
    forward_vector,
    parse_scene_cameras,
)


def _quat_rotate(quat, vector):
    """Rotate ``vector`` by the unit quaternion ``quat`` (w, x, y, z)."""
    w, x, y, z = quat
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


# -- defaults and explicit values -------------------------------------------
def test_minimal_entry_defaults():
    (cam,) = parse_scene_cameras([{"name": "wall", "x": 1.0, "y": 2.0, "z": 3.0}], "route.yaml")
    assert isinstance(cam, SceneCamera)
    assert cam.name == "wall"
    assert (cam.x, cam.y, cam.z) == (1.0, 2.0, 3.0)
    assert cam.yaw_deg == pytest.approx(0.0)
    assert cam.pitch_deg == pytest.approx(20.0)
    assert cam.fov_deg == pytest.approx(90.0)
    assert cam.topic == "/scene/wall/image/compressed"
    assert cam.frame_id == "wall_optical"
    assert cam.width is None
    assert cam.height is None
    assert cam.publish_hz is None


def test_explicit_values_are_kept():
    raw = [
        {
            "name": "east_wall",
            "x": 5.0,
            "y": -3.0,
            "z": 4.5,
            "yaw_deg": 30,
            "pitch_deg": 18,
            "fov_deg": 75,
            "topic": "/cameras/east/image/compressed",
            "frame_id": "east_optical",
            "width": 1280,
            "height": 720,
            "publish_hz": 5.0,
        }
    ]
    (cam,) = parse_scene_cameras(raw, "route.yaml")
    assert cam.name == "east_wall"
    assert (cam.x, cam.y, cam.z) == (5.0, -3.0, 4.5)
    assert cam.yaw_deg == pytest.approx(30.0)
    assert cam.pitch_deg == pytest.approx(18.0)
    assert cam.fov_deg == pytest.approx(75.0)
    assert cam.topic == "/cameras/east/image/compressed"
    assert cam.frame_id == "east_optical"
    assert cam.width == 1280
    assert cam.height == 720
    assert cam.publish_hz == pytest.approx(5.0)


def test_yaw_is_normalised():
    raw = [
        {"name": "a", "x": 0, "y": 0, "z": 1, "yaw_deg": 190},
        {"name": "b", "x": 0, "y": 0, "z": 1, "yaw_deg": -180},
    ]
    first, second = parse_scene_cameras(raw, "route.yaml")
    assert first.yaw_deg == pytest.approx(-170.0)
    assert second.yaw_deg == pytest.approx(180.0)


def test_none_is_empty():
    assert parse_scene_cameras(None, "route.yaml") == []


# -- validation errors -------------------------------------------------------
INVALID_CASES = [
    pytest.param([{"x": 0, "y": 0, "z": 1}], "'name'", id="missing-name"),
    pytest.param([{"name": "Wall-Cam", "x": 0, "y": 0, "z": 1}], "'name'", id="bad-name-dash"),
    pytest.param([{"name": "Wall_Cam", "x": 0, "y": 0, "z": 1}], "'name'", id="uppercase-name"),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1}, {"name": "wall", "x": 0, "y": 0, "z": 1}],
        "duplicates",
        id="duplicate-name",
    ),
    pytest.param([{"name": "wall", "y": 0, "z": 1}], "'x'", id="missing-x"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": True}], "'z'", id="bool-z"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 0}], "'z'", id="zero-z"),
    pytest.param([{"name": "wall", "x": float("nan"), "y": 0, "z": 1}], "'x'", id="nan-x"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "pitch_deg": 90}], "'pitch_deg'", id="pitch-90"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "fov_deg": 10}], "'fov_deg'", id="fov-10"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "fov_deg": 160}], "'fov_deg'", id="fov-160"),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "scene/wall/image"}],
        "'topic'",
        id="topic-no-leading-slash",
    ),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "/scene/wall-cam/image"}],
        "'topic'",
        id="topic-dash",
    ),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "/scene/wall/"}],
        "'topic'",
        id="topic-trailing-slash",
    ),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "/scene//wall"}],
        "'topic'",
        id="topic-double-slash",
    ),
    pytest.param(
        [
            {"name": "a", "x": 0, "y": 0, "z": 1, "topic": "/cameras/shared"},
            {"name": "b", "x": 0, "y": 0, "z": 1, "topic": "/cameras/shared"},
        ],
        "duplicates",
        id="duplicate-topic",
    ),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "/cams/1/image"}],
        "'topic'",
        id="topic-numeric-token",
    ),
    pytest.param(
        [{"name": "wall", "x": 0, "y": 0, "z": 1, "topic": "/cams/a\n"}],
        "'topic'",
        id="topic-trailing-newline",
    ),
    pytest.param([{"name": "wall\n", "x": 0, "y": 0, "z": 1}], "'name'", id="name-trailing-newline"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "frame_id": ""}], "'frame_id'", id="empty-frame-id"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "width": 32}], "'width'", id="width-32"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "height": 5000}], "'height'", id="height-5000"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "width": 640.5}], "'width'", id="width-float"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "width": True}], "'width'", id="width-bool"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "publish_hz": 0}], "'publish_hz'", id="hz-0"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "publish_hz": 31}], "'publish_hz'", id="hz-31"),
    pytest.param([{"name": "wall", "x": 0, "y": 0, "z": 1, "pitch": 18}], "pitch", id="unknown-key"),
    pytest.param(["wall"], "mapping", id="entry-not-mapping"),
]


@pytest.mark.parametrize("raw,field", INVALID_CASES)
def test_invalid_entry(raw, field):
    with pytest.raises(ValueError) as excinfo:
        parse_scene_cameras(raw, "route.yaml")
    message = str(excinfo.value)
    assert message.startswith("route.yaml: cameras[")
    assert field in message


def test_cameras_not_a_list():
    with pytest.raises(ValueError, match="'cameras' must be a list"):
        parse_scene_cameras({"name": "wall"}, "route.yaml")


# -- pose helpers ------------------------------------------------------------
@pytest.mark.parametrize(
    "yaw_deg,pitch_deg,expected",
    [
        (0.0, 0.0, (1.0, 0.0, 0.0)),
        (90.0, 0.0, (0.0, 1.0, 0.0)),
        (0.0, 30.0, (math.cos(math.radians(30)), 0.0, -math.sin(math.radians(30)))),
        (
            180.0,
            45.0,
            (
                -math.cos(math.radians(45)),
                0.0,
                -math.sin(math.radians(45)),
            ),
        ),
    ],
)
def test_forward_vector(yaw_deg, pitch_deg, expected):
    result = forward_vector(yaw_deg, pitch_deg)
    assert result == pytest.approx(expected, abs=1e-9)


@pytest.mark.parametrize("yaw_deg,pitch_deg", [(0.0, 0.0), (90.0, 0.0), (168.0, 18.0), (-45.0, 30.0), (180.0, -10.0)])
def test_camera_orientation_matches_forward(yaw_deg, pitch_deg):
    quat = camera_orientation_wxyz(yaw_deg, pitch_deg)
    assert math.sqrt(sum(component * component for component in quat)) == pytest.approx(1.0)
    rotated = _quat_rotate(quat, (1.0, 0.0, 0.0))
    assert rotated == pytest.approx(forward_vector(yaw_deg, pitch_deg), abs=1e-9)


@pytest.mark.parametrize("yaw_deg,pitch_deg", [(0.0, 0.0), (90.0, 0.0), (168.0, 18.0), (-45.0, 30.0), (180.0, -10.0)])
def test_camera_orientation_has_no_roll(yaw_deg, pitch_deg):
    quat = camera_orientation_wxyz(yaw_deg, pitch_deg)
    # The camera's left axis stays level (no roll) at any yaw and pitch.
    assert _quat_rotate(quat, (0.0, 1.0, 0.0))[2] == pytest.approx(0.0, abs=1e-9)
    if pitch_deg == 0.0:
        assert _quat_rotate(quat, (0.0, 0.0, 1.0)) == pytest.approx((0.0, 0.0, 1.0), abs=1e-9)


@pytest.mark.parametrize(
    "extra",
    [
        {"pitch_deg": 89},
        {"pitch_deg": -89},
        {"fov_deg": 20},
        {"fov_deg": 150},
        {"publish_hz": 30},
        {"width": 64, "height": 64},
        {"width": 3840, "height": 2160},
        {"topic": "/cams/a_1/image_2"},
    ],
)
def test_boundary_values_are_accepted(extra):
    entry = {"name": "wall", "x": 0, "y": 0, "z": 1}
    entry.update(extra)
    (camera,) = parse_scene_cameras([entry], "route.yaml")
    for key, value in extra.items():
        assert getattr(camera, key) == value


def test_focal_length_mm():
    assert focal_length_mm(90.0) == pytest.approx(18.0)
    head = (36.0 / 2.0) / math.tan(math.radians(130.0) / 2.0)
    assert focal_length_mm(130.0) == pytest.approx(head)

"""Unit tests for ros_metrics_bridge (no rclpy, no ROS, no broker)."""

import json
import math
import socket
import threading
import time

import numpy as np
import pytest

from ros_metrics_bridge.core import (
    DATA_STALE,
    RosMetricsState,
    gps_to_enu,
    lidar_nearest_ahead,
    load_bag_metadata,
    parse_rate_topics,
    quat_xyzw_to_rpy,
)
from ros_metrics_bridge.mqtt import (
    LABEL_VALUE_INVALID_RE,
    METRIC_ID_RE,
    RESERVED_LABELS,
    MetricsPublisher,
    build_metrics_document,
    encode_connect,
    encode_publish,
    encode_remaining_length,
)

# -- helpers -----------------------------------------------------------------


def _recv_exact(sock, count):
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _recv_packet(sock):
    """(fixed-header byte, body) of one MQTT packet."""
    header = _recv_exact(sock, 1)[0]
    length = 0
    multiplier = 1
    while True:
        byte = _recv_exact(sock, 1)[0]
        length += (byte & 0x7F) * multiplier
        if not byte & 0x80:
            break
        multiplier *= 128
    body = _recv_exact(sock, length) if length else b""
    return header, body


def _listening_socket(backlog=1):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", 0))
    server.listen(backlog)
    return server


def _row(rows, metric_id, **label_match):
    values = [
        value
        for mid, labels, value, _description in rows
        if mid == metric_id
        and all(labels.get(key) == want for key, want in label_match.items())
    ]
    assert len(values) == 1, f"{metric_id} {label_match}: {values}"
    return values[0]


def _ids(rows):
    return {mid for mid, _labels, _value, _desc in rows}


def _mode(rows):
    active = [
        labels["mode"]
        for mid, labels, value, _desc in rows
        if mid == "robot_mode" and value == 1.0
    ]
    assert len(active) == 1, active
    return active[0]


SQUARE = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]


# -- MQTT encoding -------------------------------------------------------------
@pytest.mark.parametrize(
    "value,expected",
    [
        (0, b"\x00"),
        (127, b"\x7f"),
        (128, b"\x80\x01"),
        (16383, b"\xff\x7f"),
        (16384, b"\x80\x80\x01"),
        (268435455, b"\xff\xff\xff\x7f"),
    ],
)
def test_encode_remaining_length(value, expected):
    assert encode_remaining_length(value) == expected


@pytest.mark.parametrize("value", [-1, 268435456])
def test_encode_remaining_length_out_of_range(value):
    with pytest.raises(ValueError):
        encode_remaining_length(value)


def test_encode_connect_exact_bytes():
    assert encode_connect("abc", 60) == b"\x10\x0f\x00\x04MQTT\x04\x02\x00\x3c\x00\x03abc"


def test_encode_connect_keepalive_bounds():
    with pytest.raises(ValueError):
        encode_connect("abc", -1)
    with pytest.raises(ValueError):
        encode_connect("abc", 65536)


def test_encode_connect_rejects_a_long_client_id():
    with pytest.raises(ValueError):
        encode_connect("x" * 65536)


def test_encode_publish_exact_bytes():
    assert encode_publish("a/b", b"hi") == b"\x30\x07\x00\x03a/bhi"


def test_encode_publish_long_payload():
    payload = b"z" * 200
    packet = encode_publish("t", payload)
    # remaining length = 2 + 1 + 200 = 203: 0xCB 0x01
    assert packet[:3] == b"\x30\xcb\x01"
    assert packet.endswith(payload)


def test_encode_publish_rejects_a_long_topic():
    with pytest.raises(ValueError):
        encode_publish("x" * 65536, b"")


# -- MetricsPublisher ----------------------------------------------------------
def test_publisher_publishes_to_local_server():
    server = _listening_socket()
    port = server.getsockname()[1]
    topic = "toe/state/ros/kitti"
    got = {}
    publish_seen = threading.Event()
    release = threading.Event()

    def serve():
        try:
            server.settimeout(5.0)
            conn, _addr = server.accept()
            conn.settimeout(5.0)
            got["connect_header"], got["connect_body"] = _recv_packet(conn)
            conn.sendall(b"\x20\x02\x00\x00")
            got["publish_header"], got["publish_body"] = _recv_packet(conn)
            publish_seen.set()
            release.wait(5.0)
            conn.close()
        except Exception as exc:  # surfaced by the assertions below
            got["error"] = exc
        finally:
            server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    publisher = MetricsPublisher("127.0.0.1", port, topic, "test-ros")
    try:
        publisher.start()
        publisher.submit(b'{"x":1}')
        assert publish_seen.wait(5.0), got.get("error")
        assert "error" not in got

        assert got["connect_header"] == 0x10
        assert got["connect_body"][:7] == b"\x00\x04MQTT\x04"
        assert got["publish_header"] == 0x30
        body = got["publish_body"]
        topic_bytes = topic.encode()
        assert body[:2] == len(topic_bytes).to_bytes(2, "big")
        assert body[2 : 2 + len(topic_bytes)] == topic_bytes
        assert body[2 + len(topic_bytes) :] == b'{"x":1}'

        deadline = time.monotonic() + 5.0
        while publisher.sent < 1 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert publisher.connected is True
        assert publisher.sent == 1
    finally:
        release.set()
        publisher.close()
        thread.join(5.0)


def test_publisher_without_server_does_not_block():
    probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    publisher = MetricsPublisher(
        "127.0.0.1", port, "a/b", "test-ros", connect_timeout_s=1.0, max_backoff_s=2.0
    )
    try:
        publisher.start()
        start = time.monotonic()
        publisher.submit(b"{}")
        assert time.monotonic() - start < 0.5
        start = time.monotonic()
        publisher.close()
        assert time.monotonic() - start < 3.0
    finally:
        publisher.close()


def test_publisher_retries_after_refused_connack():
    server = _listening_socket(backlog=2)
    port = server.getsockname()[1]
    retried = threading.Event()
    stop = threading.Event()
    got = {}

    def serve():
        try:
            server.settimeout(5.0)
            for attempt in range(2):
                conn, _addr = server.accept()
                conn.settimeout(5.0)
                _recv_packet(conn)  # CONNECT
                conn.sendall(b"\x20\x02\x00\x05")  # refused: not authorised
                if attempt == 1:
                    retried.set()
                    stop.wait(5.0)
                conn.close()
        except Exception as exc:
            got["error"] = exc
        finally:
            server.close()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    publisher = MetricsPublisher(
        "127.0.0.1", port, "a/b", "test-ros", connect_timeout_s=1.0, max_backoff_s=2.0
    )
    try:
        publisher.start()
        assert retried.wait(5.0), got.get("error")
        assert "error" not in got
        assert publisher.connected is False
        assert publisher.sent == 0
    finally:
        publisher.close()
        stop.set()
        thread.join(5.0)


# -- build_metrics_document ----------------------------------------------------
def test_document_uses_compact_json_and_six_decimals():
    raw = build_metrics_document(
        [("robot_gps_latitude_degrees", {}, 49.014472345, "lat")],
        {"robot": "vision-station-01"},
    )
    assert raw == (
        b'{"apiVersion":"teknoir.org/v1","kind":"Metrics","metadata":{"name":"RosMetrics"},'
        b'"spec":{"metrics":[{"metricId":"robot_gps_latitude_degrees","description":"lat",'
        b'"labels":{"robot":"vision-station-01"},"value":49.014472}]}}'
    )


def test_document_gps_precision():
    document = json.loads(
        build_metrics_document(
            [
                ("robot_gps_latitude_degrees", {}, 49.01447, ""),
                ("robot_gps_longitude_degrees", {}, 8.43240, ""),
            ],
            {},
        ).decode()
    )
    values = {m["metricId"]: m["value"] for m in document["spec"]["metrics"]}
    assert values["robot_gps_latitude_degrees"] == 49.01447
    assert values["robot_gps_longitude_degrees"] == 8.4324


def test_document_custom_name_and_shape():
    document = json.loads(
        build_metrics_document(
            [("robot_speed_mps", {}, 0.71, "")], {"node": "teknoir-master"}, name="X"
        ).decode()
    )
    assert document["apiVersion"] == "teknoir.org/v1"
    assert document["kind"] == "Metrics"
    assert document["metadata"] == {"name": "X"}
    metric = document["spec"]["metrics"][0]
    assert set(metric) == {"metricId", "description", "labels", "value"}
    assert isinstance(metric["value"], float)


def test_document_drops_empty_identity_labels():
    document = json.loads(
        build_metrics_document([("a", {"frame": "enu-start"}, 1, "")], {"robot": " ", "node": "n"}).decode()
    )
    # " " is not dropped (only the empty string is), but sanitised.
    assert document["spec"]["metrics"][0]["labels"] == {"robot": "_", "node": "n", "frame": "enu-start"}
    document = json.loads(
        build_metrics_document([("a", {}, 1, "")], {"robot": "", "node": "n"}).decode()
    )
    assert document["spec"]["metrics"][0]["labels"] == {"node": "n"}


def test_document_sanitises_label_values():
    document = json.loads(
        build_metrics_document([("a", {"camera": "left eye"}, 1, "")], {"robot": "a b"}).decode()
    )
    labels = document["spec"]["metrics"][0]["labels"]
    assert labels["robot"] == "a_b"
    assert labels["camera"] == "left_eye"
    for value in labels.values():
        assert not LABEL_VALUE_INVALID_RE.search(value)


def test_document_keeps_allowed_label_characters():
    document = json.loads(
        build_metrics_document([("a", {}, 1, "")], {"robot": "A-z_0.9:1/2"}).decode()
    )
    assert document["spec"]["metrics"][0]["labels"]["robot"] == "A-z_0.9:1/2"


def test_document_rejects_reserved_message_labels():
    assert "app" in RESERVED_LABELS
    with pytest.raises(ValueError):
        build_metrics_document([("a", {}, 1, "")], {"app": "x"})
    with pytest.raises(ValueError):
        build_metrics_document([("a", {"device_id": "x"}, 1, "")], {})


def test_document_rejects_invalid_metric_ids():
    with pytest.raises(ValueError):
        build_metrics_document([("0bad", {}, 1, "")], {})
    with pytest.raises(ValueError):
        build_metrics_document([("bad id", {}, 1, "")], {})


def test_document_replaces_non_finite_values():
    document = json.loads(
        build_metrics_document(
            [("a", {}, float("nan"), ""), ("b", {}, float("inf"), "")], {}
        ).decode()
    )
    assert [m["value"] for m in document["spec"]["metrics"]] == [0.0, 0.0]


# -- geometry ------------------------------------------------------------------
def test_quat_identity_is_zero():
    assert quat_xyzw_to_rpy(0.0, 0.0, 0.0, 1.0) == (0.0, 0.0, 0.0)


def test_quat_zero_norm_is_safe():
    assert quat_xyzw_to_rpy(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)


def test_quat_yaw_ninety_degrees():
    half = math.sqrt(0.5)
    roll, pitch, yaw = quat_xyzw_to_rpy(0.0, 0.0, half, half)
    assert roll == pytest.approx(0.0, abs=1e-9)
    assert pitch == pytest.approx(0.0, abs=1e-9)
    assert yaw == pytest.approx(math.pi / 2)


def test_quat_yaw_is_in_minus_pi_pi():
    angle = math.radians(170.0)
    roll, pitch, yaw = quat_xyzw_to_rpy(0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))
    assert yaw == pytest.approx(angle)
    angle = math.radians(-170.0)
    roll, pitch, yaw = quat_xyzw_to_rpy(0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))
    assert yaw == pytest.approx(angle)


def test_quat_pitch_ninety_degrees():
    half = math.sqrt(0.5)
    roll, pitch, yaw = quat_xyzw_to_rpy(0.0, half, 0.0, half)
    assert pitch == pytest.approx(90.0)


def test_quat_roll_ninety_degrees():
    half = math.sqrt(0.5)
    roll, pitch, yaw = quat_xyzw_to_rpy(half, 0.0, 0.0, half)
    assert roll == pytest.approx(90.0)


def test_quat_is_normalised():
    r, p, y = quat_xyzw_to_rpy(0.0, 0.0, 10.0 * math.sqrt(0.5), 10.0 * math.sqrt(0.5))
    assert y == pytest.approx(math.pi / 2)


def test_gps_to_enu_origin_is_zero():
    assert gps_to_enu(49.0, 8.0, 49.0, 8.0) == (0.0, 0.0)


def test_gps_to_enu_north_and_east():
    lat0, lon0 = 49.0, 8.0
    east, north = gps_to_enu(lat0, lon0 + 0.001, lat0, lon0)
    assert east == pytest.approx(0.001 * math.pi / 180 * math.cos(math.radians(lat0)) * 6378137.0)
    assert north == pytest.approx(0.0)
    east, north = gps_to_enu(lat0 + 0.001, lon0, lat0, lon0)
    assert east == pytest.approx(0.0)
    assert north == pytest.approx(0.001 * math.pi / 180 * 6378137.0)


def test_gps_to_enu_signs():
    east, north = gps_to_enu(49.0, 7.999, 49.0, 8.0)
    assert east < 0.0 and north == pytest.approx(0.0)
    east, north = gps_to_enu(48.999, 8.0, 49.0, 8.0)
    assert east == pytest.approx(0.0) and north < 0.0


# -- bag metadata --------------------------------------------------------------
METADATA = """\
rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  duration:
    nanoseconds: 37000000000
  starting_time:
    nanoseconds_since_epoch: 1317718734000000000
  message_count: 1234
  topics_with_message_count: []
"""


def test_load_bag_metadata(tmp_path):
    (tmp_path / "metadata.yaml").write_text(METADATA, encoding="utf-8")
    assert load_bag_metadata(tmp_path) == pytest.approx((1317718734.0, 37.0))


def test_load_bag_metadata_accepts_a_string_path(tmp_path):
    (tmp_path / "metadata.yaml").write_text(METADATA, encoding="utf-8")
    assert load_bag_metadata(str(tmp_path)) == pytest.approx((1317718734.0, 37.0))


def test_load_bag_metadata_missing_or_broken(tmp_path):
    assert load_bag_metadata(tmp_path) is None
    (tmp_path / "metadata.yaml").write_text("not: [valid", encoding="utf-8")
    assert load_bag_metadata(tmp_path) is None
    (tmp_path / "metadata.yaml").write_text("- a list\n", encoding="utf-8")
    assert load_bag_metadata(tmp_path) is None


def test_load_bag_metadata_zero_or_missing_duration(tmp_path):
    (tmp_path / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  duration:\n    nanoseconds: 0\n"
        "  starting_time:\n    nanoseconds_since_epoch: 1000000000\n",
        encoding="utf-8",
    )
    assert load_bag_metadata(tmp_path) is None
    (tmp_path / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  message_count: 1\n", encoding="utf-8"
    )
    assert load_bag_metadata(tmp_path) is None


# -- parse_rate_topics ---------------------------------------------------------
def test_parse_rate_topics():
    entries = [
        "left=/kitti/camera_color_left/camera_info",
        " right = /kitti/camera_color_right/camera_info ",
        "",
    ]
    assert parse_rate_topics(entries) == [
        ("left", "/kitti/camera_color_left/camera_info"),
        ("right", "/kitti/camera_color_right/camera_info"),
    ]


def test_parse_rate_topics_keeps_equals_in_the_topic():
    assert parse_rate_topics(["cam=/a=b/c"]) == [("cam", "/a=b/c")]


def test_parse_rate_topics_empty():
    assert parse_rate_topics([]) == []
    assert parse_rate_topics(None) == []


@pytest.mark.parametrize("entry", ["noequals", "=/topic", "name=", "name=   "])
def test_parse_rate_topics_malformed(entry):
    with pytest.raises(ValueError):
        parse_rate_topics([entry])


def test_parse_rate_topics_rejects_non_strings():
    with pytest.raises(ValueError):
        parse_rate_topics([1])


# -- PointCloud2 ---------------------------------------------------------------
# KITTI Velodyne: 18-byte points, x/y/z at 0/4/8 (FLOAT32), then ring at 16.
KITTI_FIELDS = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("ring", 16, 4)]


def _kitti_bytes(points, bigendian=False):
    """Pack [(x, y, z, ring)] into 18-byte KITTI points."""
    endian = ">" if bigendian else "<"
    out = bytearray()
    for x, y, z, ring in points:
        out += np.array([x], dtype=endian + "f4").tobytes()
        out += np.array([y], dtype=endian + "f4").tobytes()
        out += np.array([z], dtype=endian + "f4").tobytes()
        out += b"\x00\x00\x00\x00"  # padding at offset 12
        out += np.array([ring], dtype=endian + "u2").tobytes()
    return bytes(out)


def test_lidar_nearest_ahead_kitti_layout():
    data = _kitti_bytes([(10.0, 0.0, 0.0, 1), (5.0, 0.2, 0.0, 2), (50.0, 0.0, 0.0, 3)])
    assert lidar_nearest_ahead(data, 3, 1, 18, KITTI_FIELDS) == pytest.approx(5.0)


def test_lidar_nearest_ahead_ignores_hood_and_side_returns():
    data = _kitti_bytes(
        [
            (1.5, 0.0, 0.0, 0),  # on the hood (x < 3)
            (10.0, 1.5, 0.0, 0),  # beside the corridor (|y| > 1)
            (10.0, 0.0, 2.0, 0),  # above the corridor (z > 1.5)
            (20.0, 0.0, -1.5, 0),  # below the corridor (z < -1.3)
            (25.0, 0.0, 0.0, 0),  # the only one ahead
        ]
    )
    assert lidar_nearest_ahead(data, 5, 1, 18, KITTI_FIELDS) == pytest.approx(25.0)


def test_lidar_nearest_ahead_respects_limits():
    data = _kitti_bytes([(70.0, 0.0, 0.0, 0), (40.0, 0.0, 0.0, 0)])
    assert lidar_nearest_ahead(data, 2, 1, 18, KITTI_FIELDS, x_max=60.0) == pytest.approx(40.0)
    assert lidar_nearest_ahead(data, 2, 1, 18, KITTI_FIELDS, x_min=45.0) is None
    assert lidar_nearest_ahead(data, 2, 1, 18, KITTI_FIELDS, x_min=45.0, x_max=80.0) == pytest.approx(70.0)


def test_lidar_nearest_ahead_bigendian():
    data = _kitti_bytes([(9.0, 0.0, 0.0, 0), (7.0, 0.0, 0.0, 0)], bigendian=True)
    assert lidar_nearest_ahead(data, 2, 1, 18, KITTI_FIELDS, is_bigendian=True) == pytest.approx(7.0)


def test_lidar_nearest_ahead_skips_non_finite_points():
    data = _kitti_bytes([(float("nan"), 0.0, 0.0, 0), (12.0, 0.0, 0.0, 0), (float("inf"), 0.0, 0.0, 0)])
    assert lidar_nearest_ahead(data, 3, 1, 18, KITTI_FIELDS) == pytest.approx(12.0)


def test_lidar_nearest_ahead_empty_returns_none():
    data = _kitti_bytes([(100.0, 0.0, 0.0, 0), (0.0, 5.0, 0.0, 0)])
    assert lidar_nearest_ahead(data, 2, 1, 18, KITTI_FIELDS) is None


def test_lidar_nearest_ahead_accepts_a_memoryview():
    data = memoryview(_kitti_bytes([(8.0, 0.0, 0.0, 0)]))
    assert lidar_nearest_ahead(data, 1, 1, 18, KITTI_FIELDS) == pytest.approx(8.0)


def test_lidar_nearest_ahead_invalid_inputs():
    data = _kitti_bytes([(8.0, 0.0, 0.0, 0)])
    assert lidar_nearest_ahead(data, 0, 1, 18, KITTI_FIELDS) is None
    assert lidar_nearest_ahead(data, 1, 1, 0, KITTI_FIELDS) is None
    assert lidar_nearest_ahead(b"\x00" * 17, 1, 1, 18, KITTI_FIELDS) is None  # truncated
    assert lidar_nearest_ahead(data, 1, 1, 18, [("x", 0, 7)]) is None  # no y/z
    assert lidar_nearest_ahead(data, 1, 1, 18, [("x", 0, 99), ("y", 4, 7), ("z", 8, 7)]) is None


def test_lidar_nearest_ahead_32_byte_cloud():
    fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 16, 7)]
    dtype = np.dtype({"names": ["x", "y", "z", "intensity"], "formats": ["<f4"] * 4,
                      "offsets": [0, 4, 8, 16], "itemsize": 32})
    points = np.zeros(2, dtype=dtype)
    points["x"] = [11.0, 4.0]
    data = points.tobytes()
    assert lidar_nearest_ahead(data, 2, 1, 32, fields) == pytest.approx(4.0)


# -- RosMetricsState -----------------------------------------------------------
def test_state_is_quiet_without_data():
    state = RosMetricsState(started_at=0.0)
    rows = state.snapshot(0.0)
    assert _ids(rows) == {"robot_mode", "robot_faults_active", "robot_fault_active"}
    assert _mode(rows) == "IDLE"
    assert sorted(l["mode"] for m, l, _v, _d in rows if m == "robot_mode") == sorted(
        ["DRIVING", "STOPPED", "IDLE"]
    )
    assert _row(rows, "robot_faults_active") == 0.0
    assert _row(rows, "robot_fault_active", fault=DATA_STALE) == 0.0


def test_state_mode_driving_and_stopped():
    state = RosMetricsState(started_at=0.0)
    state.on_speed(100.0, 1.0, 5.0, 0.0, 0.0)
    rows = state.snapshot(1.5)
    assert _mode(rows) == "DRIVING"
    assert _row(rows, "robot_speed_mps") == pytest.approx(5.0)

    state.on_speed(100.1, 2.0, 0.1, 0.0, 0.0)
    assert _mode(state.snapshot(2.5)) == "STOPPED"


def test_state_mode_threshold_is_inclusive():
    state = RosMetricsState(started_at=0.0)
    state.on_speed(100.0, 1.0, 0.3, 0.0, 0.0)
    assert _mode(state.snapshot(1.1)) == "DRIVING"
    state.on_speed(100.1, 2.0, 0.2999, 0.0, 0.0)
    assert _mode(state.snapshot(2.1)) == "STOPPED"


def test_state_mode_idle_when_speed_goes_stale():
    state = RosMetricsState(stale_after=3.0, started_at=0.0)
    state.on_speed(100.0, 1.0, 10.0, 0.0, 0.0)
    assert _mode(state.snapshot(3.9)) == "DRIVING"
    assert _mode(state.snapshot(4.1)) == "IDLE"


def test_state_speed_is_hypot_of_x_and_y():
    state = RosMetricsState(started_at=0.0)
    state.on_speed(100.0, 1.0, 3.0, 4.0, 999.0)
    assert _row(state.snapshot(1.0), "robot_speed_mps") == pytest.approx(5.0)


def test_state_distance_integrates_wall_time_and_caps_stalls():
    state = RosMetricsState(started_at=0.0)
    state.on_speed(100.0, 0.0, 2.0, 0.0, 0.0)
    state.on_speed(100.5, 0.5, 2.0, 0.0, 0.0)  # 2 m/s over 0.5 s = 1 m
    state.on_speed(101.0, 1.0, 2.0, 0.0, 0.0)  # another 1 m
    assert _row(state.snapshot(1.0), "robot_distance_travelled_meters_total") == pytest.approx(2.0)
    # A 10 s gap is a stall (bag paused): no distance is invented.
    state.on_speed(101.5, 11.0, 2.0, 0.0, 0.0)
    assert _row(state.snapshot(11.0), "robot_distance_travelled_meters_total") == pytest.approx(2.0)


def test_state_pose_from_fix_is_enu_from_the_first_fix():
    state = RosMetricsState(started_at=0.0)
    state.on_fix(100.0, 1.0, 49.0, 8.0, 111.0)
    rows = state.snapshot(1.0)
    assert _row(rows, "robot_pose_x", frame="enu-start") == pytest.approx(0.0)
    assert _row(rows, "robot_pose_y", frame="enu-start") == pytest.approx(0.0)
    assert "robot_pose_theta" not in _ids(rows)

    state.on_fix(100.1, 1.2, 49.0001, 8.0001, 111.0)
    rows = state.snapshot(1.2)
    expect_east, expect_north = gps_to_enu(49.0001, 8.0001, 49.0, 8.0)
    assert _row(rows, "robot_pose_x", frame="enu-start") == pytest.approx(expect_east)
    assert _row(rows, "robot_pose_y", frame="enu-start") == pytest.approx(expect_north)
    assert _row(rows, "robot_gps_altitude_meters") == pytest.approx(111.0)
    assert _row(rows, "robot_gps_latitude_degrees") == pytest.approx(49.0001)
    assert _row(rows, "robot_gps_longitude_degrees") == pytest.approx(8.0001)


def test_state_fix_rejects_non_finite_coordinates():
    state = RosMetricsState(started_at=0.0)
    state.on_fix(100.0, 1.0, float("nan"), 8.0, 0.0)
    assert "robot_gps_latitude_degrees" not in _ids(state.snapshot(1.0))


def test_state_pose_theta_from_imu():
    state = RosMetricsState(started_at=0.0)
    half = math.sqrt(0.5)
    state.on_imu(100.0, 1.0, 0.0, 0.0, half, half, 0.25)
    rows = state.snapshot(1.0)
    assert _row(rows, "robot_pose_theta", frame="enu-start") == pytest.approx(math.pi / 2)
    assert _row(rows, "sensor_imu_yaw_rad") == pytest.approx(math.pi / 2)
    assert _row(rows, "robot_yaw_rate_rps") == pytest.approx(0.25)
    assert _row(rows, "robot_pitch_degrees") == pytest.approx(0.0, abs=1e-9)
    assert _row(rows, "robot_roll_degrees") == pytest.approx(0.0, abs=1e-9)


def test_state_progress_needs_metadata_and_task():
    state = RosMetricsState(
        started_at=0.0, bag_metadata=(1317718734.0, 37.0), task="replay-kitti"
    )
    state.on_speed(1317718734.0 + 18.5, 1.0, 0.0, 0.0, 0.0)
    rows = state.snapshot(1.0)
    assert _row(rows, "robot_task_progress_percent", task="replay-kitti") == pytest.approx(50.0)

    without_task = RosMetricsState(started_at=0.0, bag_metadata=(0.0, 37.0))
    without_task.on_speed(1.0, 1.0, 0.0, 0.0, 0.0)
    assert "robot_task_progress_percent" not in _ids(without_task.snapshot(1.0))


def test_state_progress_is_clamped():
    state = RosMetricsState(
        started_at=0.0, bag_metadata=(1000.0, 20.0), task="t"
    )
    state.on_speed(2000.0, 1.0, 0.0, 0.0, 0.0)
    assert _row(state.snapshot(1.0), "robot_task_progress_percent", task="t") == 100.0
    state2 = RosMetricsState(started_at=0.0, bag_metadata=(1000.0, 20.0), task="t")
    state2.on_speed(900.0, 1.0, 0.0, 0.0, 0.0)
    assert _row(state2.snapshot(1.0), "robot_task_progress_percent", task="t") == 0.0


def test_state_loop_detection_resets_the_origin():
    state = RosMetricsState(
        started_at=0.0, bag_metadata=(1000.0, 37.0), task="t", bag_configured=True
    )
    state.on_fix(1036.0, 1.0, 49.0, 8.0, 111.0)
    state.on_fix(1036.5, 2.0, 49.0001, 8.0001, 111.0)
    assert _row(state.snapshot(2.0), "robot_pose_x", frame="enu-start") > 0.0

    # The bag jumps back to its start: new loop, origin reset to this fix.
    state.on_fix(1000.0, 3.0, 49.0002, 8.0, 111.0)
    rows = state.snapshot(3.0)
    assert _row(rows, "robot_replay_loops_total") == 1.0
    assert _row(rows, "robot_pose_x", frame="enu-start") == pytest.approx(0.0)
    assert _row(rows, "robot_pose_y", frame="enu-start") == pytest.approx(0.0)

    state.on_fix(1000.5, 4.0, 49.0003, 8.0, 111.0)
    assert _row(state.snapshot(4.0), "robot_replay_loops_total") == 1.0


def test_state_loop_detection_ignores_small_backwards_steps():
    state = RosMetricsState(started_at=0.0, bag_configured=True)
    state.on_speed(10.0, 1.0, 1.0, 0.0, 0.0)
    state.on_speed(10.5, 2.0, 1.0, 0.0, 0.0)
    state.on_speed(10.4, 3.0, 1.0, 0.0, 0.0)  # sub-second jitter, not a loop
    assert _row(state.snapshot(3.0), "robot_replay_loops_total") == 0.0
    state.on_speed(9.0, 4.0, 1.0, 0.0, 0.0)  # a whole second back: a loop
    assert _row(state.snapshot(4.0), "robot_replay_loops_total") == 1.0


def test_state_rtf_measures_bag_time_per_wall_second():
    state = RosMetricsState(started_at=0.0, bag_configured=True)
    state.on_speed(100.0, 1.0, 0.0, 0.0, 0.0)
    assert "robot_replay_real_time_factor" not in _ids(state.snapshot(1.0))
    state.on_speed(101.0, 2.0, 0.0, 0.0, 0.0)  # 1 bag s in 1 wall s
    assert _row(state.snapshot(2.0), "robot_replay_real_time_factor") == pytest.approx(1.0)
    state.on_speed(101.5, 3.0, 0.0, 0.0, 0.0)  # half a bag s in a wall s
    assert _row(state.snapshot(3.0), "robot_replay_real_time_factor") == pytest.approx(0.5)


def test_state_rtf_is_not_corrupted_by_a_loop():
    state = RosMetricsState(started_at=0.0, bag_configured=True)
    state.on_speed(1035.0, 1.0, 0.0, 0.0, 0.0)
    assert "robot_replay_real_time_factor" not in _ids(state.snapshot(1.0))
    state.on_speed(1036.0, 2.0, 0.0, 0.0, 0.0)  # RTF 1.0
    assert _row(state.snapshot(2.0), "robot_replay_real_time_factor") == pytest.approx(1.0)
    # Loop back: the loop-crossing interval must not measure a negative delta.
    state.on_speed(1000.0, 3.0, 0.0, 0.0, 0.0)
    rows = state.snapshot(3.0)
    assert _row(rows, "robot_replay_loops_total") == 1.0
    assert _row(rows, "robot_replay_real_time_factor") == pytest.approx(1.0)
    state.on_speed(1001.0, 4.0, 0.0, 0.0, 0.0)
    assert _row(state.snapshot(4.0), "robot_replay_real_time_factor") == pytest.approx(1.0)


def test_state_rtf_and_loops_only_with_a_bag():
    state = RosMetricsState(started_at=0.0, bag_configured=False)
    state.on_speed(100.0, 1.0, 1.0, 0.0, 0.0)
    state.on_speed(101.0, 2.0, 1.0, 0.0, 0.0)
    ids = _ids(state.snapshot(2.0))
    assert "robot_replay_loops_total" not in ids
    assert "robot_replay_real_time_factor" not in ids


def test_state_data_stale_fault():
    state = RosMetricsState(stale_after=3.0, started_at=0.0, speed=True, fix=True)
    # Nothing received at all: stale once the full window has passed.
    assert _row(state.snapshot(2.9), "robot_fault_active", fault=DATA_STALE) == 0.0
    assert _row(state.snapshot(3.1), "robot_fault_active", fault=DATA_STALE) == 1.0
    assert _row(state.snapshot(3.1), "robot_faults_active") == 1.0

    state.on_speed(100.0, 4.0, 1.0, 0.0, 0.0)
    state.on_fix(100.0, 4.0, 49.0, 8.0, 0.0)
    assert _row(state.snapshot(6.9), "robot_fault_active", fault=DATA_STALE) == 0.0
    # Only the speed stops coming: stale again.
    state.on_fix(101.0, 8.0, 49.0, 8.0, 0.0)
    assert _row(state.snapshot(8.0), "robot_fault_active", fault=DATA_STALE) == 1.0


def test_state_unconfigured_topics_never_cause_stale():
    state = RosMetricsState(stale_after=0.1, started_at=0.0, speed=True)
    state.on_speed(100.0, 1.0, 1.0, 0.0, 0.0)
    assert _row(state.snapshot(10.0), "robot_fault_active", fault=DATA_STALE) == 1.0


def test_state_rate_topics():
    state = RosMetricsState(
        started_at=0.0, rate_names=["left", "right"]
    )
    # "never seen" topics are not emitted.
    assert "robot_camera_fps" not in _ids(state.snapshot(5.0))
    for _ in range(10):
        state.on_rate_topic("left", 10.0)
    rows = state.snapshot(10.0)
    assert _row(rows, "robot_camera_fps", camera="left") == pytest.approx(2.0)  # 10 / 5 s
    assert [
        labels["camera"] for mid, labels, _v, _d in rows if mid == "robot_camera_fps"
    ] == ["left"]
    # Counters reset each snapshot.
    assert _row(state.snapshot(6.0), "robot_camera_fps", camera="left") == 0.0
    state.on_rate_topic("right", 6.0)
    assert _row(state.snapshot(7.0), "robot_camera_fps", camera="right") == pytest.approx(1.0)


def test_state_rate_topic_clears_the_stale_fault():
    state = RosMetricsState(stale_after=3.0, started_at=0.0, rate_names=["left"])
    assert _row(state.snapshot(3.1), "robot_fault_active", fault=DATA_STALE) == 1.0
    state.on_rate_topic("left", 4.0)
    assert _row(state.snapshot(4.0), "robot_fault_active", fault=DATA_STALE) == 0.0
    assert _row(state.snapshot(7.5), "robot_fault_active", fault=DATA_STALE) == 1.0


def test_state_unknown_rate_topic_is_ignored():
    state = RosMetricsState(started_at=0.0, rate_names=["left"])
    state.on_rate_topic("ghost", 0.0)  # no exception
    assert "robot_camera_fps" not in _ids(state.snapshot(1.0))


def test_state_pointcloud():
    state = RosMetricsState(started_at=0.0, pointcloud=True)
    state.on_pointcloud(100.0, 1.0, 120000, 12.5, nearest_computed=True)
    # Skipped sweep (nearest_computed=False) keeps the last nearest return.
    state.on_pointcloud(100.1, 2.0, 120000, None)
    rows = state.snapshot(2.0)
    assert _row(rows, "robot_lidar_points") == 120000.0
    assert _row(rows, "robot_lidar_nearest_ahead_meters") == pytest.approx(12.5)
    assert _row(rows, "robot_lidar_scan_fps") == pytest.approx(1.0)  # 2 sweeps / 2 s
    # Computed sweep with empty corridor clears the nearest return.
    state.on_pointcloud(100.2, 3.0, 120000, None, nearest_computed=True)
    assert "robot_lidar_nearest_ahead_meters" not in _ids(state.snapshot(3.0))


def test_state_rtf_omitted_while_stale():
    state = RosMetricsState(
        stale_after=3.0,
        started_at=0.0,
        bag_metadata=(1000.0, 38.5),
        task="replay-kitti",
        bag_configured=True,
        speed=True,
    )
    state.on_speed(1000.0, 1.0, 5.0, 0.0, 0.0)
    state.snapshot(1.0)
    state.on_speed(1005.0, 6.0, 5.0, 0.0, 0.0)
    rows = state.snapshot(6.0)
    assert _row(rows, "robot_replay_real_time_factor") == pytest.approx(1.0)
    # Bag stops; past stale_after RTF is dropped instead of holding 1.00x.
    stale_rows = state.snapshot(12.0)
    assert _row(stale_rows, "robot_fault_active", fault=DATA_STALE) == 1.0
    assert "robot_replay_real_time_factor" not in _ids(stale_rows)
    # Resuming re-seeds RTF without flashing the pre-stall value on the first tick.
    state.on_speed(1005.5, 13.0, 5.0, 0.0, 0.0)
    assert "robot_replay_real_time_factor" not in _ids(state.snapshot(13.0))
    state.on_speed(1010.5, 18.0, 5.0, 0.0, 0.0)
    resumed = state.snapshot(18.0)
    assert _row(resumed, "robot_replay_real_time_factor") == pytest.approx(1.0)


def test_state_pointcloud_without_a_nearest_return():
    state = RosMetricsState(started_at=0.0, pointcloud=True)
    state.on_pointcloud(100.0, 1.0, 5000, None)
    ids = _ids(state.snapshot(1.0))
    assert "robot_lidar_points" in ids
    assert "robot_lidar_nearest_ahead_meters" not in ids


def test_state_configured_topics_and_validation():
    state = RosMetricsState(
        started_at=0.0, speed=True, fix=True, imu=True, pointcloud=True,
        rate_names=["left"],
    )
    assert state.configured_topics == [
        "speed", "fix", "imu", "pointcloud", "rate:left",
    ]
    with pytest.raises(ValueError):
        RosMetricsState(rate_names=["", ])
    with pytest.raises(ValueError):
        RosMetricsState(rate_names=["a", "a"])
    with pytest.raises(ValueError):
        RosMetricsState(stale_after=-1.0)


def test_state_rows_match_the_metric_id_regex():
    state = RosMetricsState(
        started_at=0.0, bag_metadata=(1000.0, 37.0), task="t", bag_configured=True,
        speed=True, fix=True, imu=True, pointcloud=True, rate_names=["left"],
    )
    state.on_speed(1001.0, 1.0, 4.0, 0.0, 0.0)
    state.on_fix(1001.0, 1.0, 49.0, 8.0, 111.0)
    state.on_imu(1001.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.1)
    state.on_pointcloud(1001.0, 1.0, 100, 9.0)
    state.on_rate_topic("left", 1.0)
    rows = state.snapshot(5.0)
    for metric_id, _labels, value, _desc in rows:
        assert METRIC_ID_RE.match(metric_id), metric_id
        assert math.isfinite(value), metric_id
    assert build_metrics_document(rows, {"robot": "vision-station-01"}).startswith(
        b'{"apiVersion":"teknoir.org/v1"'
    )


def test_state_loop_boundary_ignores_interleaved_stragglers():
    state = RosMetricsState(
        started_at=0.0,
        bag_metadata=(1000.0, 38.5),
        task="replay-kitti",
        bag_configured=True,
        speed=True,
        fix=True,
        pointcloud=True,
    )
    # Loop 0 ends near 1038.5
    state.on_fix(1000.0, 1.0, 49.0, 8.0, 110.0)
    state.on_fix(1038.4, 39.4, 49.002, 8.002, 112.0)
    state.on_speed(1038.4, 39.4, 10.0, 0.0, 0.0)

    # Loop 1 begins on speed at 1000.0
    state.on_speed(1000.0, 39.5, 5.0, 0.0, 0.0)
    assert state.replay_loops == 1

    # Straggler pointcloud and fix from end of loop 0 arrive 20ms later:
    # must NOT bounce _max_stamp back up or poison the new ENU origin.
    state.on_pointcloud(1038.45, 39.52, 120000, 10.0)
    state.on_fix(1038.48, 39.53, 49.0021, 8.0021, 112.0)

    # Next message from loop 1 must NOT trigger a second loop increment, and
    # the first real loop 1 fix becomes the new (0, 0) ENU origin.
    state.on_fix(1000.05, 39.55, 49.0, 8.0, 110.0)
    assert state.replay_loops == 1
    rows = state.snapshot(40.0)
    assert _row(rows, "robot_pose_x", frame="enu-start") == pytest.approx(0.0)
    assert _row(rows, "robot_pose_y", frame="enu-start") == pytest.approx(0.0)
    assert _row(rows, "robot_replay_loops_total") == 1.0
